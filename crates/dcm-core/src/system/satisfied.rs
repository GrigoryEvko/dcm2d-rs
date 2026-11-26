//! The test `satisfied` (slot 107) of the d nodes and the r nodes after a solve (task S.3, part b).
//!
//! `DCM2_idimension_system::post_solve_satisfied` (0x63b640) asks slot 107 of each solved node. The slot measures
//! the constraint in the present view and compares the measure with the value of the constraint. The tolerance is the
//! linear resolution L (manager globals +88), or the angular resolution A (+96) for an angle.
//!
//! The base `DCM2_d_node::satisfied` (0x40f150) first reads the transform of each end that has none of the type bits
//! 0xA703800 (`DCM2_geometry::transform(DCM2_transform_2d *) const`, 0x5b4480). The function writes only into a local
//! copy, thus the port does not do it. Then slot 122 (`is_a_minimum`) gives `true` at once if it is not the base
//! function. Slot 122 of the base vtable (0xdb7960) is `DCM2_v_node::is_a_minimum` (0x287540), thus the original does
//! not call it. Only `DCM2_minimum_d_node` (0x6f2670) overrides it.
//!
//! [`SatisfiedMeasure`] tells which classes the port measures. The port gives `true` with no measure for the other
//! classes that the scenarios reach: refer to [`System::d_satisfied_measure`].

use std::f64::consts::TAU;

use dcm_frustum::app::Application;

use super::System;
use super::nodes::{DNode, GNode, RNode};
use crate::branch::jbe;
use crate::construct::geometry::BondGeometry;
use crate::measure::dimension_points::{HelpVector, dm_measured_distance, get_dimension_points};
use crate::measure::residual::dm_measured_value;
use crate::measure::roots::CircleRoot;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};

/// The bit of the dimension data flags (byte +122, 0x40) with which `DCM2_dm_distance` (0x395570) uses the help
/// points of the dimension data.
const DATA_HELP_POINTS: u32 = 0x40_0000;

/// The flag of the dimension data (+120, 0x40) with which the alignment of two lines is specified.
const PP_ALIGNMENT: u32 = 0x40;

/// The measure of slot 107 that the port has for a node.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum SatisfiedMeasure {
    /// The port measures the constraint as the original does.
    Measured,
    /// The port does not measure the constraint. The result is `true` (task S.3).
    NotMeasured,
}

/// Return `true` for a circle or a fixed-radius circle.
fn is_circle(kind: GeometryKind) -> bool {
    matches!(kind, GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE)
}

impl<F: Application> System<F> {
    /// The two g nodes of the bonds of a d node (+120 and its pair +64).
    fn satisfied_ends(&self, d: Id<DNode>) -> [Id<GNode>; 2] {
        self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node)
    }

    /// The bond geometry of a g node with no read log. [`Self::satisfied_reads`] records the reads of a part child
    /// in the sequence of the original, thus the measures do not record them again. O(1).
    fn quiet_geometry(&self, g: Id<GNode>) -> BondGeometry {
        BondGeometry {
            frustum: None,
            ..self.bond_geometry(g)
        }
    }

    /// The value of a point or a line in the present view, as [`Self::view_value`], with no read log. O(1).
    ///
    /// # Panics
    ///
    /// For a geometry that is not a point or a line.
    fn quiet_value(&self, g: Id<GNode>) -> GeometryValue {
        let view = self.bond_globals().view;
        let geometry = self.quiet_geometry(g);
        match geometry.kind {
            GeometryKind::POINT => GeometryValue::Point {
                position: geometry.value(&view),
            },
            GeometryKind::LINE => GeometryValue::Line {
                point: geometry.line_base_point(&view),
                direction: geometry.line_direction(&view, true, true),
            },
            kind => panic!(
                "the value of the geometry type {} in satisfied (0x40f150) is not a point or a line",
                kind.0
            ),
        }
    }

    /// Tell if the port measures slot 107 of a d node. O(1).
    ///
    /// The port measures SYMMETRIC (9), EQUAL_DISTANCE (13), ANGLE (1), CONCENTRIC (2), PARALLEL (4),
    /// PERPENDICULAR (5), and EQUAL_RADIUS (12). It also measures a DISTANCE (0) or a COINCIDENT (6) between two
    /// geometries with no radius, or between a point (g1) and a circle (g2).
    ///
    /// The port does not measure a TANGENT (7), a DISTANCE or a COINCIDENT with a different pair of ends that has
    /// a circle, a MIDPOINT (14), and a PATTERNED (16). For these classes, `DCM2_dm_distance` (0x395570) needs
    /// `DCM2_get_dimension_points` (0x38dea0) for all pairs, `find_help_points`, and `check_ends`, and the other
    /// classes need `DCM2_geometries_midpoint` and `DCM2_geometries_patterned` (task S.3).
    ///
    /// # Panics
    ///
    /// For a type that the scenarios do not reach (task S.3).
    #[must_use]
    pub fn d_satisfied_measure(&self, d: Id<DNode>) -> SatisfiedMeasure {
        let kind = self.d_nodes[d].kind.0;
        let ends = self.satisfied_ends(d).map(|g| self.geometry(g).kind);
        match kind {
            1 | 2 | 4 | 5 | 9 | 12 | 13 => SatisfiedMeasure::Measured,
            0 | 6 => {
                let point_circle = ends[0] == GeometryKind::POINT && is_circle(ends[1]);
                if point_circle || !(is_circle(ends[0]) || is_circle(ends[1])) {
                    SatisfiedMeasure::Measured
                } else {
                    SatisfiedMeasure::NotMeasured
                }
            }
            7 | 14 | 16 => SatisfiedMeasure::NotMeasured,
            _ => panic!("satisfied (slot 107, 0x40f150) of the d node type {kind} comes with task S.3"),
        }
    }

    /// `satisfied(0, 0, false)` (slot 107) of a d node: `true` if the constraint is satisfied in the present view.
    /// O(1).
    ///
    /// SYMMETRIC uses [`Self::symmetric_satisfied`] (0x401960), and EQUAL_DISTANCE uses
    /// [`Self::equal_distance_satisfied`] (0x462f00). The other types use the base function (0x40f150):
    ///
    /// | Type | Measure m | Result |
    /// |---|---|---|
    /// | ANGLE | `DCM2_dm_measured_value` of the two lines | r = \|m − t\|, A > \|r − trunc(r/2π + 0.5)·2π\| |
    /// | CONCENTRIC | the length of c1 − c2 | L > m |
    /// | PARALLEL | \|d1 × d2\| | A > m, then slot 183 |
    /// | PERPENDICULAR | \|d1 · d2\| | A > m, then slot 183 |
    /// | EQUAL_RADIUS | \|r1 − r2\| | L > m |
    /// | DISTANCE, COINCIDENT | refer to [`Self::distance_satisfied`] | L > \|\|m\| − \|t\|\| |
    ///
    /// t is the value of slot 95 ([`Self::solved_value`]). Each compare is `comisd` with `seta`: a NaN gives
    /// `false`. A class that [`Self::d_satisfied_measure`] does not measure gives `true`.
    ///
    /// # Panics
    ///
    /// For a d node with the equal derivative handler (+288), with the bit 0 of +296 (no help points, and the
    /// parametric coincident), with a specified pp alignment, and for the panics of [`Self::d_satisfied_measure`]
    /// and [`Self::distance_satisfied`] (task S.3).
    #[must_use]
    pub fn d_node_satisfied(&self, d: Id<DNode>) -> bool {
        let node = &self.d_nodes[d];
        match node.kind.0 {
            9 => return self.symmetric_satisfied(d),
            13 => return self.equal_distance_satisfied(d),
            _ => {}
        }
        if self.d_satisfied_measure(d) == SatisfiedMeasure::NotMeasured {
            return true;
        }
        assert!(
            node.equal.is_none() && node.flags & 1 == 0,
            "satisfied (0x40f150) of a d node with a handler at +288 or the bit 0 of +296 comes with task S.3"
        );
        let view = self.bond_globals().view;
        let (linear, angular) = (self.globals.resolutions.linear, self.globals.resolutions.angular);
        let [g1, g2] = self.satisfied_ends(d).map(|g| self.quiet_geometry(g));
        let t = self.solved_value(d);
        match node.kind.0 {
            1 => {
                let [v1, v2] = self.satisfied_ends(d).map(|g| self.quiet_value(g));
                let m = dm_measured_value(ConstraintKind::ANGLE, &v1, &v2, angular)
                    .expect("DCM2_dm_measured_value of two lines with ANGLE has a value");
                let r = (m - t).abs();
                angular > (r - d3u::maths::trunc(r / TAU + 0.5) * TAU).abs()
            }
            2 => linear > (g1.value(&view) - g2.value(&view)).length(),
            4 | 5 => {
                let (d1, d2) = (
                    g1.line_direction(&view, true, true),
                    g2.line_direction(&view, true, true),
                );
                let m = if node.kind.0 == 4 {
                    d1.cross(d2).abs()
                } else {
                    d1.dot(d2).abs()
                };
                // `comisd A, m` with `jbe` to the result 0 (0x40f8e1): a NaN gives `false`.
                if jbe(angular, m) {
                    return false;
                }
                assert!(
                    node.data.flags & PP_ALIGNMENT == 0,
                    "the direction test of pp_alignment_satisfied (slot 183, 0x85be50) comes with task S.3"
                );
                true
            }
            12 => linear > (g1.radius(&view) - g2.radius(&view)).abs(),
            _ => self.distance_satisfied(d, t),
        }
    }

    /// The DISTANCE (0) and COINCIDENT (6) part of `DCM2_d_node::satisfied` (0x40f150). O(1).
    ///
    /// Slot 93 (`measure_dimension`, 0x415ac0) measures m. A DISTANCE goes through `measure_undirected_distance`
    /// (0x40a310) with the target t, and a COINCIDENT goes directly to `DCM2_dm_distance` (0x395570) with the target
    /// 0.0. The sign of m has no effect on the result.
    ///
    /// - Two ends with no radius, and the circle root 0 or two lines: `DCM2_m_1d` measures m. The port does not have
    ///   `DCM2_m_1d`, thus it uses [`dm_measured_value`] of the two ends.
    /// - A point and a circle: `DCM2_correct_dimension_points` (0x38f3c0) gets the dimension points of the root
    ///   ([`get_dimension_points`]) and their distance e, with the sign − for the result 2. If L > |e − target|,
    ///   m is the target.
    ///
    /// Then a DISTANCE with a circle and a minimum-distance root asks `verify_min_dist_satisfied` (0x40a650):
    /// L > ||m| − `DCM2_dm_measured_distance`(root, g1, g2, true)|. The result is L > ||m| − |t||. A DISTANCE that is
    /// not between two points also asks `specified_half_spaces_satisfied` (0x40efa0), which gives `true` with no
    /// specified half space.
    ///
    /// # Panics
    ///
    /// - For ||m| − |t|| in [L/2, 2L] with `DCM2_m_1d`: its last bits can change the result there (task N.3).
    ///   Also for two lines that are not parallel, for which [`dm_measured_value`] has no value.
    /// - For an offset (+296 bit 2), a directed distance, the help points of the dimension data, a circle with the
    ///   root 0, and a specified half space (task S.3).
    /// - For a point and a circle that `DCM2_correct_dimension_points` does not correct at the first test
    ///   (`find_help_points` and `check_ends`, task S.3).
    #[must_use]
    pub fn distance_satisfied(&self, d: Id<DNode>, t: f64) -> bool {
        let node = &self.d_nodes[d];
        let distance = node.kind == ConstraintKind::DISTANCE;
        assert!(
            node.flags & 4 == 0 && node.data.directed.is_none() && node.data.flags & DATA_HELP_POINTS == 0,
            "satisfied (0x40f150) of an offset, a directed distance, or the help points of the data comes with \
             task S.3"
        );
        let view = self.bond_globals().view;
        let (linear, angular) = (self.globals.resolutions.linear, self.globals.resolutions.angular);
        let ends = self.satisfied_ends(d);
        let kinds = ends.map(|g| self.geometry(g).kind);
        let root = node.circle_roots[1];
        let m = if is_circle(kinds[1]) {
            assert!(
                root != 0,
                "satisfied (0x40f150) of a circle with the circle root 0 comes with task S.3"
            );
            let [g1, g2] = ends.map(|g| self.quiet_geometry(g));
            let (mut h1, mut h2) = (HelpVector::default(), HelpVector::default());
            let points = get_dimension_points(&g1, &g2, &node.data, root, &mut h1, &mut h2, &view, linear);
            let state = self.globals.apply_state;
            let sign = if points == 2 { -1.0 } else { 1.0 };
            let e = (h1.vector(state, true) - h2.vector(state, true)).length() * sign;
            let target = if distance { t } else { 0.0 };
            assert!(
                points != 0 && linear > (e - target).abs(),
                "find_help_points and check_ends of DCM2_correct_dimension_points (0x38f3c0) come with task S.3"
            );
            if distance && CircleRoot(root).is_minimum_distance() {
                let measured = dm_measured_distance(root, &g1, &g2, true, &node.data, &view, (linear, angular));
                // `comisd L, |…|` with `seta` (0x40a6f0): a NaN gives `false`, as `jbe`.
                if jbe(linear, (target.abs() - measured).abs()) {
                    return false;
                }
            }
            target
        } else {
            let [v1, v2] = ends.map(|g| self.quiet_value(g));
            let m = dm_measured_value(node.kind, &v1, &v2, angular).unwrap_or_else(|| {
                panic!("DCM2_m_1d (DCM2_dm_distance, 0x395570) of two lines that are not parallel comes with task N.3")
            });
            let e = (m.abs() - t.abs()).abs();
            assert!(
                !(e >= 0.5 * linear && e <= 2.0 * linear),
                "the exact measure of DCM2_m_1d near the linear resolution in satisfied (0x40f150) comes with task \
                 N.3"
            );
            m
        };
        let satisfied = linear > (m.abs() - t.abs()).abs();
        let two_points = kinds.iter().all(|&k| k == GeometryKind::POINT);
        if satisfied && distance && !two_points {
            assert!(
                node.data.half_spaces == [0, 0],
                "half_space_satisfied of specified_half_spaces_satisfied (0x40efa0) comes with task S.3"
            );
        }
        satisfied
    }

    /// `DCM2_d_node::split_satisfied()` (0x40aa10): `true` if each end is identical to its split parent. O(1).
    ///
    /// `DCM2_g_node_util::identical_to_split_parent` (0x608de0) gives `true` for a node with no split parent (slot
    /// 48, `parent`).
    ///
    /// # Panics
    ///
    /// For an end with a parent ([`super::nodes::GNode::original`]): the compare with the parent comes with task S.3.
    #[must_use]
    pub fn split_satisfied(&self, d: Id<DNode>) -> bool {
        for g in self.satisfied_ends(d) {
            assert!(
                self.g_nodes[g].original.is_none(),
                "identical_to_split_parent (0x608de0) of a node with a parent comes with task S.3"
            );
        }
        true
    }

    /// Tell if the port measures slot 107 of an r node. O(1).
    ///
    /// The port measures RADIUS (3). It does not measure PATTERN_VALUE (27): the pattern geometry (slot 86) and
    /// slot 372 of the object of g node slot 138 come with task B.4.
    ///
    /// # Panics
    ///
    /// For a different type (task S.3).
    #[must_use]
    pub fn r_satisfied_measure(&self, r: Id<RNode>) -> SatisfiedMeasure {
        match self.r_nodes[r].kind.0 {
            3 => SatisfiedMeasure::Measured,
            27 => SatisfiedMeasure::NotMeasured,
            kind => panic!("satisfied (slot 107, 0x93fc50) of the r node type {kind} comes with task S.3"),
        }
    }

    /// `DCM2_r_node::satisfied(0, 0, false)` (slot 107, 0x93fc50) of an r node. O(1).
    ///
    /// Slot 82 (0x93dd40) and slot 170 (0x287b50) of the base class give 0. A drag construction (+248 bit 1, slot 88)
    /// gives `true` at once only with a passive radius bond. The port keeps no passive state of a radius bond (task
    /// L.3), thus the original also measures each r node of the port. For RADIUS, t is the value of
    /// the dimension data (slot 95), m is the radius of the circle (slot 92, `measured_value`), and the result is
    /// L > |t − m| (`comisd` with `seta`).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::r_satisfied_measure`].
    #[must_use]
    pub fn r_node_satisfied(&self, r: Id<RNode>) -> bool {
        if self.r_satisfied_measure(r) == SatisfiedMeasure::NotMeasured {
            return true;
        }
        let node = &self.r_nodes[r];
        let view = self.bond_globals().view;
        let m = self.quiet_geometry(node.g_node).radius(&view);
        self.globals.resolutions.linear > (node.data.value() - m).abs()
    }
}

#[cfg(test)]
mod tests;
