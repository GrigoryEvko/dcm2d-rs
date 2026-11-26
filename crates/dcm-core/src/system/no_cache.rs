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

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::System;
use super::nodes::GNode;
use crate::construct::geometry::{FrustumRead, record_frustum_read, take_frustum_reads};
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;

/// One value read of a line in a reader of the system.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum LineRead {
    /// `line_base_point` (slot 51): `DCM_line_point` for a line with no cache
    Point,
    /// `line_direction` (slot 52): `DCM_line_direction` for a line with no cache
    Direction,
}

impl<F> System<F> {
    /// The value that a reader of the geometry of `g` uses: the cached value ([`Self::cached_value`]). A part child
    /// has no cache: it uses the last answers of the application for its pointer, which are the answers of the last
    /// read of its parent ([`super::nodes::Geometry::answers`]). O(k) in the copies.
    #[must_use]
    pub fn read_value(&self, g: Id<GNode>) -> Option<GeometryValue> {
        if self.geometry(g).frustum_reads {
            let parent = self.g_nodes[g].part_parent.unwrap_or(g);
            self.geometry(parent).answers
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
    /// # Panics
    ///
    /// If an answer of the application is not bit for bit the value that the read used. The port reads the answers of
    /// the last refresh, thus the application must not change a geometry during a solve.
    pub fn send_frustum_reads(&mut self) {
        for read in take_frustum_reads() {
            let (name, used, answer) = match read {
                FrustumRead::LinePoint(app, used) => ("line_point", used, self.app.line_point(app)),
                FrustumRead::LineDirection(app, used) => ("line_direction", used, self.app.line_direction(app)),
            };
            let answer = Vec2::new(answer[0], answer[1]);
            assert!(
                answer.x.to_bits() == used.x.to_bits() && answer.y.to_bits() == used.y.to_bits(),
                "{name} gave {answer:?}, but the port used {used:?} for a geometry with no cache (0x5b4110). The \
                 application must not change a geometry during a solve: task K.3"
            );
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
    use crate::model::kinds::GeometryKind;
    use crate::model::list::NodeList;
    use crate::model::view::ApplyState;
    use crate::system::nodes::Geometry;
    use crate::system::test_app::{Shape, TestApp};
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
    #[should_panic(expected = "must not change a geometry during a solve")]
    fn a_changed_answer_stops_the_port() {
        let (mut s, line, copy) = line_and_copy();
        s.update_g_cache(line, true, 0);
        s.app.shapes.insert(1, Shape::Line([5.0, 2.0], [3.0, 4.0]));
        s.record_line_reads(copy, &[LineRead::Point]);
        s.send_frustum_reads();
    }
}
