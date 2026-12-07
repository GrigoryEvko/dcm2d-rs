//! The value reads of a geometry with no cache: the plain `DCM2_geometry` of a part child (task K.3 part d).
//!
//! The copy constructor of a part child (0x5b4110) makes a plain `DCM2_geometry`. Its refresh slots 175 and 176 are
//! empty, thus it has no cache, and each value read in the solve of its partition calls the application:
//! `DCM2_geometry::line_base_point` (0x5b71c0) calls `DCM_line_point`, and `DCM2_geometry::line_direction`
//! (0x5b99e0) calls `DCM_line_direction`. A probe of the original (`tests/part_reads.rs` of `dcm-oracle`) gives the
//! functions that read the part child in a solve.
//!
//! The port reads the last answers of the application for the pointer of the part child: the answers of the last
//! refresh of its parent ([`super::nodes::Geometry::answers`]). It records each read in the read log of the thread
//! (`construct::geometry::record_frustum_read`). The readers of `BondGeometry` record the reads of
//! the constructions. The readers of the system record their reads with [`System::record_line_reads`].
//! [`System::send_frustum_reads`] sends the callbacks of the log, in their order, before the next callback of the
//! system and at the end of a solve.

use dcm_frustum::app::Application;

use super::nodes::{GNode, Geometry};
use super::type_classes::GComp;
use super::{Partition, System};
use crate::construct::dispatch::{GeometrySolver, ZeroRadius};
use crate::construct::geometry::{
    BondGeometry, FrustumRead, frustum_read_count, frustum_reads_of, record_frustum_read, remove_frustum_reads,
    take_frustum_reads,
};
use crate::model::arena::{Arena, Id};
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;

/// One value read of a line in a reader of the system.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum LineRead {
    /// `line_base_point` (slot 51): `DCM_line_point` for a line with no cache
    Point,
    /// `line_direction` (slot 52): `DCM_line_direction` for a line with no cache
    Direction,
}

/// The part child whose value the geometry of `n` reads, or `None` for a geometry with a cache
/// ([`super::nodes::Geometry::frustum_reads`]). O(1) for a part child, and O(n) in the g nodes for a copy of a part
/// child, because a geometry has no link back to its g node.
///
/// A part child gives itself. A `DCM2_copy_geometry` of a part child (for example a split child) gives the g node of
/// its original (+392): the reads of the copy go to slots 51 and 52 of the original, and the original calls the
/// application. The copy and the original have the same application pointer. If the g node of the original is erased,
/// the result is `None`.
#[must_use]
pub fn no_cache_source_of(g_nodes: &Arena<GNode>, geometries: &Arena<Geometry>, n: Id<GNode>) -> Option<Id<GNode>> {
    let geometry = &geometries[g_nodes[n].geometry];
    if !geometry.frustum_reads {
        return None;
    }
    let Some(root) = geometry.original else {
        return Some(n);
    };
    g_nodes.iter().find(|(_, node)| node.geometry == root).map(|(id, _)| id)
}

/// The last answers of the application that the geometry of `n` with no cache reads: the answers of the parent of
/// its part child ([`no_cache_source_of`]). `None` for a geometry with a cache. O(n) in the g nodes for a copy.
#[must_use]
pub fn no_cache_answers_of(
    g_nodes: &Arena<GNode>,
    geometries: &Arena<Geometry>,
    n: Id<GNode>,
) -> Option<GeometryValue> {
    let source = no_cache_source_of(g_nodes, geometries, n)?;
    let parent = g_nodes[source].part_parent.unwrap_or(source);
    geometries[g_nodes[parent].geometry].answers
}

impl<F> System<F> {
    /// The value that a reader of the geometry of `g` uses: the cached value ([`Self::cached_value`]). A part child
    /// has no cache: it uses the last answers of the application for its pointer, which are the answers of the last
    /// read of its parent ([`super::nodes::Geometry::answers`]). O(k) in the copies.
    ///
    /// A `DCM2_copy_geometry` of a part child (a split child of a part child) reads the value of its original:
    /// `DCM2_copy_geometry::line_base_point` (0x5b7430) and `line_direction` (0x5bcd40) call slots 51 and 52 of the
    /// original (+392), and the original with no cache calls the application. Thus the copy also uses the answers of
    /// the parent of that part child ([`no_cache_answers_of`]).
    #[must_use]
    pub fn read_value(&self, g: Id<GNode>) -> Option<GeometryValue> {
        if self.geometry(g).frustum_reads {
            no_cache_answers_of(&self.g_nodes, &self.geometries, g)
        } else {
            self.cached_value(g)
        }
    }

    /// Record the reads `reads` of a reader of the system on the geometry of `g`, in their order. A geometry with a
    /// cache records nothing. O(r) in the reads.
    ///
    /// # Panics
    ///
    /// If the geometry has no cache and it is not a line with the answers of the application.
    pub fn record_line_reads(&self, g: Id<GNode>, reads: &[LineRead]) {
        let geometry = self.geometry(g);
        if !geometry.frustum_reads {
            return;
        }
        let Some(GeometryValue::Line { point, direction }) = self.read_value(g) else {
            panic!(
                "a read of the geometry type {} with no cache (0x5b4110) is not ported: task K.3",
                geometry.kind.0
            );
        };
        for read in reads {
            record_frustum_read(match read {
                LineRead::Point => FrustumRead::LinePoint(geometry.app, point),
                LineRead::Direction => FrustumRead::LineDirection(geometry.app, direction),
            });
        }
    }
}

impl<F: Application> System<F> {
    /// Send the callbacks of the read log of this thread, in their order: `line_point` for each read of a base point,
    /// and `line_direction` for each read of a direction. O(r) in the reads.
    ///
    /// The adapter sends the log also before each callback (`AppFrustum::frustum`), thus a read never comes after a
    /// callback that the original sends after it.
    ///
    /// # Panics
    ///
    /// If an answer of the application is not bit for bit the value that the read used. The port reads the answers of
    /// the last refresh, thus the application must not change a geometry during a solve.
    pub fn send_frustum_reads(&mut self) {
        self.app.send_frustum_reads();
    }

    /// Run the root function `run` on `solver`, with the answer of geometry slot 59 (`allow_zero_radius`) if the root
    /// asks it, and the reads of a part child in the order of the original (refer to [`ZeroRadius`]). O(r) in the
    /// reads.
    ///
    /// The original calls the root one time, and asks the frustum at the point of the ask. The port runs the root on
    /// a copy with [`ZeroRadius::Ask`] first. If the copy asks, the reads of the copy before the ask stay in the read
    /// log: they occur before the answer. The port removes the reads of the copy after the ask, gets the answer for
    /// the geometry `moving(i)` of the bond `i` that asks, and runs the root again with the answer. The second run
    /// reads the same values up to the ask, thus the port removes those reads of the second run.
    ///
    /// Found in the CAD model of the seed 979 (size 30): `DCM2_variable_circle_set_g_g_g_root` (0x9474c0) calls
    /// `DCM2_r_cp_pp_l` one time, and the original reads the line with no cache three times.
    ///
    /// # Panics
    ///
    /// If the second run does not read the same values as the first run up to the ask.
    pub(crate) fn run_asking_zero_radius<'a, R>(
        &self,
        solver: &mut GeometrySolver<'a>,
        moving: impl FnOnce(usize) -> Id<GNode>,
        run: impl Fn(&mut GeometrySolver<'a>) -> R,
    ) -> R {
        let start = frustum_read_count();
        let mut first = solver.clone();
        first.zero_radius = ZeroRadius::Ask;
        let result = run(&mut first);
        let ZeroRadius::Asked(i, asked) = first.zero_radius else {
            *solver = first;
            return result;
        };
        let _after_the_ask = remove_frustum_reads(asked..frustum_read_count());
        let prefix = frustum_reads_of(start..asked);
        solver.zero_radius = ZeroRadius::Answer(self.allow_zero_radius(moving(i)));
        let base = frustum_read_count();
        let result = run(solver);
        let again = remove_frustum_reads(base..base + prefix.len());
        assert!(
            again == prefix,
            "the second run of a root with the answer of allow_zero_radius (0x5b16d0) reads other values of a part \
             child before the ask: task K.3"
        );
        result
    }

    /// The part children with no cache in the unknown list of `p`, from the head. O(n).
    fn no_cache_nodes(&self, p: Id<Partition>) -> Vec<Id<GNode>> {
        nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown)
            .into_iter()
            .filter(|&g| self.geometry(g).frustum_reads)
            .collect()
    }

    /// The reads of `initialise_type_classes(0, d_fixed_eq, d_fixed_ne)` (0x280fc0, decompiled line 415 of
    /// `prune_overconstrained`) for the part children of `p`, with no class. O(n).
    ///
    /// The prune does not call this function: the make of the classes ([`Self::initialise_type_classes`]) sends the
    /// reads, from `set_fixed_excitation` (0xb3d360) of each class of a part child ([`Self::fixed_excitation_reads`]).
    /// This function sends the same reads with the same gate: [`Self::use_type_classes`], then for each part child of
    /// the unknown list from the head, the reads of its direction class (1) and of its line class (1025). The probe
    /// measures these 9 reads for a part child. The other nodes have a cache, thus their reads send no callback.
    ///
    /// # Panics
    ///
    /// For a part child that is not a fixed line: the type classes of that shape are not measured (task K.3).
    pub fn type_class_reads(&self, p: Id<Partition>) {
        if !self.use_type_classes() {
            return;
        }
        for g in self.no_cache_nodes(p) {
            self.fixed_excitation_reads(g, GComp::DIRECTION);
            self.fixed_excitation_reads(g, GComp::LINE);
        }
    }

    /// The guard of the reads of slot 107 (`DCM2_d_node::satisfied`, 0x40f150) of `d` for a measure whose reads of a
    /// part child have no port. O(1).
    ///
    /// The measures of slot 107 record the reads of a part child in their sequence: a DISTANCE or a COINCIDENT of a
    /// line and a point ([`Self::distance_satisfied_reads`]), and a PARALLEL or a PERPENDICULAR (the direction of each
    /// end, refer to [`Self::d_node_satisfied`]). The other measures call this guard before they read an end.
    ///
    /// # Panics
    ///
    /// If an end of `d` is a part child with no cache (task K.3).
    pub fn assert_no_satisfied_reads(&self, d: Id<super::nodes::DNode>) {
        let node = &self.d_nodes[d];
        let part_child = (node.bonds.iter()).any(|&h| self.geometry(self.bonds[h].g_node).frustum_reads);
        assert!(
            !part_child,
            "the reads of satisfied (0x40f150) of the type {} with a part child are not measured: task K.3",
            node.kind.0
        );
    }

    /// The reads of the part child of a DISTANCE or a COINCIDENT `d` in slot 107 (`DCM2_d_node::satisfied`, 0x40f150).
    /// O(1).
    ///
    /// The probe measures these reads for a line with no cache and a point:
    ///
    /// - A distance: `measure_undirected_distance` (0x40a310) calls `DCM2_dm_distance` (0x395570). `DCM2_m_l_p`
    ///   (0xb23260) or `DCM2_m_p_l` (0xb22280) reads the direction, then the base point.
    ///   `DCM2_dm_best_dimension_points` (0x390540) projects onto the line with `DCM2_ln_projected_point` (0x5c2d40):
    ///   the base point, then the direction. Then `DCM2_dimension_root_changed` (0x38d540) calls `DCM2_r_l_p` or
    ///   `DCM2_r_p_l`: the direction, then the base point.
    /// - A coincident: `measure_dimension` (the return address 0x415f55) makes the same reads as a distance, with no
    ///   root.
    ///
    /// # Panics
    ///
    /// For a part child at one end and a geometry that is not a point at the other end, and for a type that is not a
    /// DISTANCE or a COINCIDENT with a part child (task K.3).
    pub fn distance_satisfied_reads(&self, d: Id<super::nodes::DNode>) {
        let measure = [
            LineRead::Direction,
            LineRead::Point,
            LineRead::Point,
            LineRead::Direction,
        ];
        let root = [LineRead::Direction, LineRead::Point];
        let node = &self.d_nodes[d];
        let ends = node.bonds.map(|h| self.bonds[h].g_node);
        for (i, g) in ends.into_iter().enumerate() {
            if !self.geometry(g).frustum_reads {
                continue;
            }
            assert!(
                self.geometry(ends[1 - i]).kind == GeometryKind::POINT,
                "the reads of satisfied (0x40f150) of a part child and a geometry that is not a point are not \
                 measured: task K.3"
            );
            match node.kind {
                ConstraintKind::DISTANCE => {
                    self.record_line_reads(g, &measure);
                    self.record_line_reads(g, &root);
                }
                ConstraintKind::COINCIDENT => self.record_line_reads(g, &measure),
                kind => panic!(
                    "the reads of satisfied (0x40f150) of the type {} with a part child are not measured: task K.3",
                    kind.0
                ),
            }
        }
    }

    /// Record the reads of a part child (or of a copy of a part child) in `DCM2_dm_measured_value(kind, &m, g1, g2)`
    /// (0x38aaa0), in the sequence of the original. A measure of two geometries with a cache records nothing. The
    /// caller measures with values that record no read. O(1).
    ///
    /// The branches follow the aliases (slot 3) of the two geometries:
    ///
    /// - A point (or a circle) and a line: slot 52 (`line_direction`), then slot 51 (`line_base_point`) of the line,
    ///   then the position (slot 169) of the point. The return addresses are 0x38ad24 and 0x38ad47 for a point g1, and
    ///   0x38ab89 and 0x38aba3 for a line g1.
    /// - Two lines and the type ANGLE: slot 172 (`direction`) of g1, then of g2.
    /// - Two lines and a different type: slot 172 of g1, then of g2. If |d1 × d2| is not more than the angular
    ///   resolution A (globals +96 of g1), slot 51 of g2 and then of g1.
    ///
    /// Measured with `gdb` in the CAD model of the seed 1651: `best_depth_index` (0x930ee9) of `set_depth` reads the
    /// direction, then the base point of each part child.
    ///
    /// # Panics
    ///
    /// For a part child in a different branch (the parametric types, and `DCM2_gm_near_point`), whose reads are not
    /// measured (task K.3).
    pub(crate) fn measured_value_reads(&self, kind: ConstraintKind, g1: Id<GNode>, g2: Id<GNode>) {
        use LineRead::{Direction, Point};
        if !self.geometry(g1).frustum_reads && !self.geometry(g2).frustum_reads {
            return;
        }
        let (a1, a2) = (
            self.geometry(g1).kind.class_alias(),
            self.geometry(g2).kind.class_alias(),
        );
        match (a1, a2) {
            (GeometryKind::POINT, GeometryKind::LINE) => self.record_line_reads(g2, &[Direction, Point]),
            (GeometryKind::LINE, GeometryKind::POINT) => self.record_line_reads(g1, &[Direction, Point]),
            (GeometryKind::LINE, GeometryKind::LINE) => {
                self.record_line_reads(g1, &[Direction]);
                self.record_line_reads(g2, &[Direction]);
                if kind == ConstraintKind::ANGLE {
                    return;
                }
                let view = self.bond_globals().view;
                let direction = |g| {
                    let b = BondGeometry {
                        frustum: None,
                        ..self.bond_geometry(g)
                    };
                    b.direction(&view)
                };
                // `D3U_vec2::operator*` is the cross product.
                let cross = direction(g1).cross(direction(g2));
                // `fabs(c) > A` is false also for a NaN: `jbe` gives the reads.
                if crate::branch::jbe(cross.abs(), self.globals.resolutions.angular) {
                    self.record_line_reads(g2, &[Point]);
                    self.record_line_reads(g1, &[Point]);
                }
            }
            (a1, a2) => panic!(
                "the reads of DCM2_dm_measured_value (0x38aaa0) of a geometry with no cache and the aliases {} and {} \
                 are not measured: task K.3",
                a1.0, a2.0
            ),
        }
    }

    /// Record the reads of a part child (or of a copy of a part child) in `DCM2_derivatives::dm_residual(g1, g2,
    /// data, k)` (0x3d3320) of one component of a dimension row, in the sequence of the original. `kind` is the type of
    /// the data (+8). Two geometries with a cache record nothing. O(1).
    ///
    /// The branches follow the types (+24) of the two geometries:
    ///
    /// - A point or a circle (0, 2, 12) and a line: slot 52 (`line_direction`), then slot 51 (`line_base_point`) of
    ///   the line, then slot 169 of the other geometry. The return addresses are 0x3d3cdd and 0x3d3cfa for a line g2.
    /// - A line and a point or a circle: the same reads of the line g1.
    /// - Two lines and the type 0 (DISTANCE) or 6 (COINCIDENT): slot 52 and slot 51 of g1, then slot 51 of g2.
    /// - Two lines and a different type: slot 52 of g1, then of g2 (the angle).
    ///
    /// Measured with `gdb` in the CAD model of the seed 419 (size 30): the residuals of a point and a part child read
    /// the direction, then the base point of the part child.
    ///
    /// # Panics
    ///
    /// For a part child with a geometry of a different type, whose branches are not measured (task K.3).
    pub(crate) fn dm_residual_reads(&self, kind: ConstraintKind, g1: Id<GNode>, g2: Id<GNode>) {
        use LineRead::{Direction, Point};
        if !self.geometry(g1).frustum_reads && !self.geometry(g2).frustum_reads {
            return;
        }
        let (t1, t2) = (self.geometry(g1).kind.0, self.geometry(g2).kind.0);
        match (t1, t2) {
            (0 | 2 | 12, 1) => self.record_line_reads(g2, &[Direction, Point]),
            (1, 0 | 2 | 12) => self.record_line_reads(g1, &[Direction, Point]),
            (1, 1) if kind.0 == 0 || kind.0 == 6 => {
                self.record_line_reads(g1, &[Direction, Point]);
                self.record_line_reads(g2, &[Point]);
            }
            (1, 1) => {
                self.record_line_reads(g1, &[Direction]);
                self.record_line_reads(g2, &[Direction]);
            }
            _ => panic!(
                "the reads of dm_residual (0x3d3320) of a geometry with no cache and the types {t1} and {t2} are not \
                 measured: task K.3"
            ),
        }
    }

    /// Record the reads of a part child (or of a copy of a part child) in `DCM2_derivatives::dm_derivatives(ng1, ng2,
    /// data, ρ, k, shared, …)` (0x3f48e0) of one component of a dimension row, in the sequence of the original. `kind`
    /// is the type of the data (+8), `shared` the argument `a6` (`shared_line_angle_freedoms`), and `byte_104` the
    /// byte +104 of the globals of g1. Two geometries with a cache record nothing. O(1).
    ///
    /// The branches follow the numeric types of the two geometries:
    ///
    /// - A point or a circle and a line: slot 52 (`line_direction`) of the line, then slot 169 of the other
    ///   geometry. The return address is 0x3f5fcd for a line g2.
    /// - A line and a point or a circle: slot 52 of the line g1.
    /// - Two lines and a type that is not 0 (DISTANCE) or 6 (COINCIDENT): no read.
    /// - Two lines, the type 0 or 6, and the byte +104: slot 172 (`direction`) of g1, which reads slot 52.
    /// - Two lines, the type 0 or 6, and `shared` clear: slot 51 of g1, slot 51 of g2, slot 52 of g1, and slot 52 of
    ///   g2 (the decompiled lines 2165 thru 2192).
    /// - Two lines, the type 0 or 6, and `shared` set: no read.
    ///
    /// Measured with `gdb` in the CAD model of the seed 419 (size 30): each derivative of a point and a part child
    /// reads the direction of the part child.
    ///
    /// # Panics
    ///
    /// For a part child with a geometry of a different type, whose branches are not measured (task K.3).
    pub(crate) fn dm_derivatives_reads(
        &self,
        kind: ConstraintKind,
        [g1, g2]: [Id<GNode>; 2],
        shared: bool,
        byte_104: bool,
    ) {
        use LineRead::{Direction, Point};
        if !self.geometry(g1).frustum_reads && !self.geometry(g2).frustum_reads {
            return;
        }
        let (t1, t2) = (self.geometry(g1).kind.0, self.geometry(g2).kind.0);
        match (t1, t2) {
            (0 | 2 | 12, 1) => self.record_line_reads(g2, &[Direction]),
            (1, 0 | 2 | 12) => self.record_line_reads(g1, &[Direction]),
            (1, 1) if kind.0 != 0 && kind.0 != 6 => {}
            (1, 1) if byte_104 => self.record_line_reads(g1, &[Direction]),
            (1, 1) if !shared => {
                self.record_line_reads(g1, &[Point]);
                self.record_line_reads(g2, &[Point]);
                self.record_line_reads(g1, &[Direction]);
                self.record_line_reads(g2, &[Direction]);
            }
            (1, 1) => {}
            _ => panic!(
                "the reads of dm_derivatives (0x3f48e0) of a geometry with no cache and the types {t1} and {t2} are \
                 not measured: task K.3"
            ),
        }
    }

    /// Make sure that the read log of this thread is empty at the start of a public call. O(1).
    ///
    /// # Panics
    ///
    /// If the log has reads: a call of the system did not send them ([`Self::send_frustum_reads`]).
    pub fn assert_no_frustum_reads(&self) {
        let reads = take_frustum_reads();
        assert!(
            reads.is_empty(),
            "the read log has {} reads of a geometry with no cache from an earlier call: task K.3",
            reads.len()
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::construct::geometry::ViewContext;
    use crate::model::list::NodeList;
    use crate::model::view::ApplyState;
    use crate::system::nodes::Geometry;
    use crate::system::test_app::{Shape, TestApp};
    use d3u::geom::Vec2;
    use dcm_types::AppPtr;

    /// A system with the line 1 (point (1, 2), direction (3, 4)) and its plain copy with no cache.
    fn line_and_copy() -> (System<TestApp>, Id<GNode>, Id<GNode>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Line([1.0, 2.0], [3.0, 4.0]));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let line = s.add_g(AppPtr::from_addr(1)).expect("a line");
        let bonds = s.bond_lists.insert(NodeList::new());
        let copy = s.insert_g_node(Geometry::part_copy_of(s.geometry(line)), bonds);
        s.g_nodes[copy].part_parent = Some(line);
        s.g_nodes[line].part_children.push(copy);
        s.app.take_log();
        (s, line, copy)
    }

    #[test]
    fn the_copy_reads_the_raw_answers_of_the_last_read_of_its_parent() {
        let (mut s, line, copy) = line_and_copy();
        assert!(s.geometry(copy).frustum_reads && s.geometry(copy).cached.is_none());
        let raw = GeometryValue::Line {
            point: Vec2::new(1.0, 2.0),
            direction: Vec2::new(3.0, 4.0),
        };
        // The read of `add_g` gave the first answers.
        assert_eq!(s.read_value(copy), Some(raw));
        s.app.shapes.insert(1, Shape::Line([1.0, 2.0], [0.0, 2.0]));
        // The refresh of the copy refreshes its parent (slot 316).
        s.update_g_cache(copy, true, 0);
        assert_eq!(s.app.take_log(), ["line_point(1)", "line_direction(1)"]);
        let raw = GeometryValue::Line {
            point: Vec2::new(1.0, 2.0),
            direction: Vec2::new(0.0, 2.0),
        };
        assert_eq!(s.read_value(copy), Some(raw));
        assert_eq!((s.geometry(copy).cached, s.geometry(copy).answers), (None, None));
        assert_eq!(
            s.read_value(line),
            Some(GeometryValue::Line {
                point: Vec2::new(1.0, 2.0),
                direction: Vec2::new(0.0, 1.0),
            })
        );
    }

    #[test]
    fn each_read_of_the_copy_calls_the_application_in_its_order() {
        let (mut s, line, copy) = line_and_copy();
        s.update_g_cache(line, true, 0);
        s.app.take_log();
        let view = ViewContext {
            state: ApplyState(0),
            angular: 1.0e-10,
            epsilon: 1.0e-12,
            renorm: false,
        };
        let g = s.bond_geometry(copy);
        assert_eq!(g.kind, GeometryKind::LINE);
        // `direction(true, true)` reads the raw direction (3, 4) and normalises it, as 0x5b99e0 does.
        assert_eq!(g.direction(&view), Vec2::new(0.6, 0.8));
        assert_eq!(g.value(&view), Vec2::new(1.0, 2.0));
        s.record_line_reads(copy, &[LineRead::Point]);
        // A geometry with a cache records nothing.
        let _ = s.bond_geometry(line).direction(&view);
        s.record_line_reads(line, &[LineRead::Direction]);
        assert!(s.app.take_log().is_empty());
        s.send_frustum_reads();
        assert_eq!(
            s.app.take_log(),
            ["line_direction(1)", "line_point(1)", "line_point(1)"]
        );
        s.assert_no_frustum_reads();
    }

    #[test]
    fn a_copy_of_a_part_child_reads_through_its_original() {
        let (mut s, line, child) = line_and_copy();
        s.update_g_cache(line, true, 0);
        s.app.take_log();
        let id = s.g_nodes[child].geometry;
        let geometry = Geometry::copy_of(&s.geometries[id], id);
        assert!(geometry.frustum_reads && geometry.cached.is_none());
        let bonds = s.bond_lists.insert(NodeList::new());
        let split = s.insert_g_node(geometry, bonds);
        assert_eq!(no_cache_source_of(&s.g_nodes, &s.geometries, split), Some(child));
        assert_eq!(s.read_value(split), s.read_value(child));
        let view = ViewContext {
            state: ApplyState(0),
            angular: 1.0e-10,
            epsilon: 1.0e-12,
            renorm: false,
        };
        let g = s.bond_geometry(split);
        assert!(g.copy);
        assert_eq!(g.direction(&view), Vec2::new(0.6, 0.8));
        assert_eq!(g.value(&view), Vec2::new(1.0, 2.0));
        s.send_frustum_reads();
        assert_eq!(s.app.take_log(), ["line_direction(1)", "line_point(1)"]);
        // A copy of a geometry with a cache has a cache.
        let id = s.g_nodes[line].geometry;
        assert!(!Geometry::copy_of(&s.geometries[id], id).frustum_reads);
    }

    /// The model of the scenario `k3b_shared_fixed_line` after `partition()`: the part child of the fixed line 1 is in
    /// the partition P1 with the point 3, and the line is in P2 with the point 2. The result has the partitions P1 and
    /// P2 and the distance 11 of P1.
    fn shared_line() -> (
        System<TestApp>,
        Id<Partition>,
        Id<Partition>,
        Id<super::super::nodes::DNode>,
    ) {
        use dcm_types::enums::DType;
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        app.shapes.insert(2, Shape::Point([2.0, 3.0]));
        app.shapes.insert(3, Shape::Point([8.0, -4.0]));
        app.dimensions.insert(10, (DType::Distance, 1.0));
        app.dimensions.insert(11, (DType::Distance, 2.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<_> = (1..=3)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        s.add_d(AppPtr::from_addr(10), g[0], g[1]).expect("a distance");
        let d11 = s.add_d(AppPtr::from_addr(11), g[0], g[2]).expect("a distance");
        s.fix(g[0]);
        s.partition();
        s.app.take_log();
        let (p1, p2) = (s.partition_list[0], s.partition_list[1]);
        (s, p1, p2, d11)
    }

    #[test]
    fn the_prune_reads_of_a_part_child_follow_the_probe() {
        let (mut s, p1, p2, _) = shared_line();
        s.type_class_reads(p1);
        s.new_effectively_fixed(p1);
        assert!(s.effectively_fixed_process(p1), "the first round gives an update");
        assert!(!s.imply_constraints_to_pseudo_fixed_lines(p1));
        // The line in P2 has a cache: no callback.
        s.type_class_reads(p2);
        s.new_effectively_fixed(p2);
        let _ = s.effectively_fixed_process(p2);
        assert!(!s.imply_constraints_to_pseudo_fixed_lines(p2));
        s.send_frustum_reads();
        let (p, d) = ("line_point(1)", "line_direction(1)");
        assert_eq!(
            s.app.take_log(),
            [
                d, d, d, p, d, p, d, p, d, // the type classes
                p, d, d, p, d, // the first round of process_identities
                d, d, p, d, // the second round
                d  // pseudo_fixed_lines_case_1
            ]
        );
    }

    #[test]
    fn a_pass_after_a_start_again_reads_only_the_second_round() {
        let (mut s, p1, _, _) = shared_line();
        s.new_effectively_fixed(p1);
        let _ = s.effectively_fixed_process(p1);
        s.send_frustum_reads();
        s.app.take_log();
        // The fixed infos of the first call stay in the object of the partition.
        assert!(!s.effectively_fixed_process(p1));
        s.send_frustum_reads();
        let (p, d) = ("line_point(1)", "line_direction(1)");
        assert_eq!(s.app.take_log(), [d, d, p, d]);
    }

    /// A part child P with an identical X (an identity COINCIDENT of two lines) that is not fixed, at the head of the
    /// list. The first round skips X, which has no info. Then the fixed part child stacks X last, thus X gets its info
    /// and the reads of `DCM2_gm_make_identical` before P. In the second round X has its info, thus X stacks the two
    /// nodes with the copy of its info as G, which has a cache: no read.
    #[test]
    fn a_part_child_with_an_identical_reads_the_updates_of_the_two() {
        let (mut s, p1, _, _) = shared_line();
        s.app.shapes.insert(4, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        let x = s.add_g(AppPtr::from_addr(4)).expect("a line");
        let child = s.no_cache_nodes(p1)[0];
        let unknown = s.partitions[p1].unknown;
        crate::model::list::move_to_list(&mut s.g_nodes, &mut s.g_lists, x, Some(unknown), None);
        let list = s.partitions[p1].system_dimensions;
        let d = s.make_unpruned_constraint(child, x, ConstraintKind::COINCIDENT, list);
        assert_eq!(s.d_nodes[d].flags & 1, 1, "an identity d node");
        assert_eq!(s.stack_identicals(child), [child, x]);
        s.send_frustum_reads();
        s.app.take_log();
        s.new_effectively_fixed(p1);
        let _ = s.effectively_fixed_process(p1);
        s.send_frustum_reads();
        let (p, d) = ("line_point(1)", "line_direction(1)");
        assert_eq!(
            s.app.take_log(),
            [
                d, p, d, // the make of X with G = P
                p, d, d, p, d, // the info of P, then its make
            ]
        );
    }

    #[test]
    fn the_measure_of_a_distance_to_a_part_child_reads_six_values() {
        let (mut s, _, _, d11) = shared_line();
        s.distance_satisfied_reads(d11);
        s.send_frustum_reads();
        let (p, d) = ("line_point(1)", "line_direction(1)");
        assert_eq!(s.app.take_log(), [d, p, p, d, d, p]);
    }

    #[test]
    #[should_panic(expected = "the reads of satisfied (0x40f150) of the type 0 with a part child are not measured")]
    fn a_measure_with_no_ported_reads_of_a_part_child_stops() {
        let (s, _, _, d11) = shared_line();
        s.assert_no_satisfied_reads(d11);
    }

    #[test]
    fn a_solve_of_the_shared_line_reads_the_part_child_39_times() {
        let (mut s, ..) = shared_line();
        s.re_evaluate(true, dcm_types::enums::SolvingMode::StandardSolve);
        let log = s.app.take_log();
        let reads = log.iter().filter(|e| e.starts_with("line_")).count();
        // The refresh reads the line one time (two callbacks), and the solve of P1 reads the part child 39 times.
        assert_eq!(reads, 2 + 39, "{log:?}");
        s.assert_no_frustum_reads();
    }

    /// A system with the lines 1 and 2, the point 3, and the part child of the line 1 (no cache).
    fn lines_and_part_child(d2: [f64; 2]) -> (System<TestApp>, [Id<GNode>; 3]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        app.shapes.insert(2, Shape::Line([0.0, 1.0], d2));
        app.shapes.insert(3, Shape::Point([2.0, 3.0]));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<_> = (1..=3)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        let bonds = s.bond_lists.insert(NodeList::new());
        let child = s.insert_g_node(Geometry::part_copy_of(s.geometry(g[0])), bonds);
        s.g_nodes[child].part_parent = Some(g[0]);
        s.g_nodes[g[0]].part_children.push(child);
        s.app.take_log();
        (s, [child, g[1], g[2]])
    }

    #[test]
    fn the_measured_value_reads_of_a_part_child_follow_the_branches() {
        let (mut s, [child, line, point]) = lines_and_part_child([1.0, 0.0]);
        let (p, d) = ("line_point(1)", "line_direction(1)");
        // A point and a line: the direction, then the base point of the line.
        s.measured_value_reads(ConstraintKind::DISTANCE, point, child);
        s.send_frustum_reads();
        assert_eq!(s.app.take_log(), [d, p]);
        // Two parallel lines: the two directions, then the base points of g2 and of g1.
        s.measured_value_reads(ConstraintKind::DISTANCE, child, line);
        s.send_frustum_reads();
        assert_eq!(s.app.take_log(), [d, p]);
        // An angle reads only the directions.
        s.measured_value_reads(ConstraintKind::ANGLE, line, child);
        s.send_frustum_reads();
        assert_eq!(s.app.take_log(), [d]);
        // Two geometries with a cache: nothing.
        s.measured_value_reads(ConstraintKind::DISTANCE, line, point);
        s.send_frustum_reads();
        assert!(s.app.take_log().is_empty());
    }

    /// `find_angles` (0x9d4d20) measures an ANGLE with slot 93 after `solved_value`: a part child at an end sends
    /// `DCM_line_direction` (the CAD seed 14483).
    #[test]
    fn the_angle_measure_of_find_angles_reads_the_direction_of_a_part_child() {
        let (mut s, [child, line, _]) = lines_and_part_child([0.0, 1.0]);
        let list = s.partitions[s.main].system_dimensions;
        let d = s.make_unpruned_constraint(child, line, ConstraintKind::ANGLE, list);
        let _ = take_frustum_reads();
        let m = s.angle_measure(d).expect("two lines that are not parallel");
        assert!((m.abs() - std::f64::consts::FRAC_PI_2).abs() < 1.0e-12, "{m}");
        s.send_frustum_reads();
        assert_eq!(s.app.take_log(), ["line_direction(1)"]);
    }

    #[test]
    fn two_lines_that_are_not_parallel_read_no_base_point() {
        let (mut s, [child, line, _]) = lines_and_part_child([0.0, 1.0]);
        s.measured_value_reads(ConstraintKind::DISTANCE, child, line);
        s.send_frustum_reads();
        assert_eq!(s.app.take_log(), ["line_direction(1)"]);
    }

    #[test]
    fn the_residual_reads_of_a_part_child_follow_the_types() {
        let (mut s, [child, line, point]) = lines_and_part_child([1.0, 0.0]);
        let (p, d) = ("line_point(1)", "line_direction(1)");
        // A point and a line: the direction, then the base point of the line.
        s.dm_residual_reads(ConstraintKind::DISTANCE, point, child);
        s.dm_residual_reads(ConstraintKind::DISTANCE, child, point);
        s.send_frustum_reads();
        assert_eq!(s.app.take_log(), [d, p, d, p]);
        // Two lines and a distance: the direction and the base point of g1, then the base point of g2.
        s.dm_residual_reads(ConstraintKind::DISTANCE, child, line);
        s.send_frustum_reads();
        assert_eq!(s.app.take_log(), [d, p]);
        s.dm_residual_reads(ConstraintKind::COINCIDENT, line, child);
        s.send_frustum_reads();
        assert_eq!(s.app.take_log(), [p]);
        // Two lines and an angle: the two directions.
        s.dm_residual_reads(ConstraintKind::ANGLE, line, child);
        s.send_frustum_reads();
        assert_eq!(s.app.take_log(), [d]);
        // Two geometries with a cache: nothing.
        s.dm_residual_reads(ConstraintKind::DISTANCE, line, point);
        s.send_frustum_reads();
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn the_derivative_reads_of_a_part_child_follow_the_types() {
        let (mut s, [child, line, point]) = lines_and_part_child([1.0, 0.0]);
        let (p, d) = ("line_point(1)", "line_direction(1)");
        let distance = ConstraintKind::DISTANCE;
        // A point and a line: only the direction of the line.
        s.dm_derivatives_reads(distance, [point, child], false, false);
        s.dm_derivatives_reads(distance, [child, point], false, false);
        s.send_frustum_reads();
        assert_eq!(s.app.take_log(), [d, d]);
        // Two lines and a distance: the base points of g1 and g2, then the directions of g1 and g2.
        s.dm_derivatives_reads(distance, [child, line], false, false);
        s.send_frustum_reads();
        assert_eq!(s.app.take_log(), [p, d]);
        // The byte +104 reads the direction of g1 only. The shared angle freedoms and an angle read nothing.
        s.dm_derivatives_reads(distance, [line, child], false, true);
        s.dm_derivatives_reads(distance, [child, line], true, false);
        s.dm_derivatives_reads(ConstraintKind::ANGLE, [child, line], false, false);
        s.send_frustum_reads();
        assert!(s.app.take_log().is_empty());
        s.dm_derivatives_reads(distance, [child, line], false, true);
        s.send_frustum_reads();
        assert_eq!(s.app.take_log(), [d]);
    }

    #[test]
    #[should_panic(expected = "the reads of dm_residual (0x3d3320) of a geometry with no cache and the types 1 and 3")]
    fn a_residual_of_a_part_child_and_an_ellipse_stops() {
        let (mut s, [child, ..]) = lines_and_part_child([1.0, 0.0]);
        s.app.shapes.insert(9, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 2.0, 1.0));
        let ellipse = s.add_g(AppPtr::from_addr(9)).expect("an ellipse");
        s.dm_residual_reads(ConstraintKind::DISTANCE, child, ellipse);
    }

    #[test]
    #[should_panic(expected = "must not change a geometry during a solve")]
    fn a_changed_answer_stops_the_port() {
        let (mut s, line, copy) = line_and_copy();
        s.update_g_cache(line, true, 0);
        s.app.shapes.insert(1, Shape::Line([5.0, 2.0], [3.0, 4.0]));
        s.record_line_reads(copy, &[LineRead::Point]);
        s.send_frustum_reads();
    }
}
