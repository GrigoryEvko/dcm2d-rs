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

use super::nodes::{FixedState, GNode};
use super::type_classes::GComp;
use super::{Partition, System};
use crate::construct::geometry::{FrustumRead, record_frustum_read, take_frustum_reads};
use crate::model::arena::Id;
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
    /// This function sends the same reads with the same gate: [`Self::type_class_gate`], then for each part child of
    /// the unknown list from the head, the reads of its direction class (1) and of its line class (1025). The probe
    /// measures these 9 reads for a part child. The other nodes have a cache, thus their reads send no callback.
    ///
    /// # Panics
    ///
    /// For a part child that is not a fixed line: the type classes of that shape are not measured (task K.3).
    pub fn type_class_reads(&self, p: Id<Partition>) {
        if !self.type_class_gate() {
            return;
        }
        for g in self.no_cache_nodes(p) {
            self.fixed_excitation_reads(g, GComp::DIRECTION);
            self.fixed_excitation_reads(g, GComp::LINE);
        }
    }

    /// The reads of `DCM2_effectively_fixed::process(unknown_list)` (0x4cbb00, decompiled line 787 of
    /// `prune_overconstrained`) for the part children of `p`. O(n).
    ///
    /// `process` calls `process_identities` (0x4cb400) again while one of its three steps gives an update. Each fixed
    /// point or line of the list stacks its identicals, and `DCM2_fixed_info::update_freedom` (0x4ca4a0) acts on each.
    /// For a part child with no identity d node, the stack is the child only:
    ///
    /// 1. The first round makes the `DCM2_line` of the fixed info from the child (`line_base_point`, then
    ///    `line_direction`, 0x4ca565 and 0x4ca58f). Then `DCM2_gm_make_identical` (0x4ca620) reads the direction
    ///    (`DCM2_t_make_parallel`), then the base point and the direction (`DCM2_ln_projected_point`). The result is an
    ///    update, thus a second round occurs.
    /// 2. The second round: `DCM2_geometry::identical` (0x4ca69c) reads the direction (`DCM2_geometries_parallel`),
    ///    then the direction and the base point (`DCM2_gm_distance_to_point`). Then
    ///    `inconsistent_geometric_angle_with` (0x4ca5e9) reads the direction. The result is no update.
    ///
    /// The probe measures these 9 reads. The rounds of the nodes with a cache send no callback. The port does not
    /// read the other two steps (`process_angles` and `process_line_positions`): they read no part child in the
    /// measured scenarios.
    ///
    /// With `first` false (a pass of the rules after a start again in one `prune_overconstrained`), the fixed info of
    /// the child exists, thus only the second round occurs: 4 reads. Measured with `gdb` in the generated model of the
    /// seed 15920 (the profile `cad`): four prunes have a second call of `process`, and each second call reads only
    /// the second round (0x4ca69c and 0x4ca5e9). The first call of each prune reads the two rounds. One of the second
    /// calls comes after the start again of the symmetry ladder.
    ///
    /// # Panics
    ///
    /// For a part child that is not a fixed line, or that has an identity d node (task K.3).
    pub fn effectively_fixed_reads(&self, p: Id<Partition>, first: bool) {
        let children = self.no_cache_nodes(p);
        for &g in &children {
            self.assert_fixed_line(g, "DCM2_effectively_fixed::process_identities (0x4cb400)");
            let identity = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
                .into_iter()
                .any(|h| self.d_nodes[self.bonds[h].d_node].flags & 1 != 0);
            assert!(
                !identity,
                "the identicals of a part child in process_identities (0x4cb400) are not ported: task K.3"
            );
        }
        if first {
            for &g in &children {
                self.record_line_reads(g, &[LineRead::Point, LineRead::Direction]);
                self.record_line_reads(g, &[LineRead::Direction, LineRead::Point, LineRead::Direction]);
            }
        }
        for &g in &children {
            self.record_line_reads(g, &[LineRead::Direction, LineRead::Direction, LineRead::Point]);
            self.record_line_reads(g, &[LineRead::Direction]);
        }
    }

    /// The reads of `pseudo_fixed_lines_case_1` (0x9dcdc0) of `DCM2_imply_constraints_to_pseudo_fixed_lines`
    /// (0x9e3900, decompiled line 918 of `prune_overconstrained`) for the part children of `p`. O(n).
    ///
    /// The first loop walks the unknown list from the head. Each fixed line reads `direction(true, true)` (slot 172,
    /// 0x9dce5f), and the loop stops at the first direction that is parallel to (0, 1) (`DCM2_vec_2d::parallel`,
    /// 0xb7fe90: `A > |d × (0, 1)|`). Then that line reads its direction again (0x9dcee8, the decompiled line 91), and
    /// the second loop acts only on the lines that are not fixed (line 105). As for the other rules, the port uses
    /// the result `false` for the rule. The scenario `k3d_shared_vertical_line` measures the two reads of a vertical
    /// part child.
    ///
    /// # Panics
    ///
    /// If the loop stops, the list has a part child, and the list has a line that is not fixed: the second loop is
    /// not ported (task K.3).
    pub fn pseudo_fixed_line_reads(&self, p: Id<Partition>) {
        let angular = self.globals.resolutions.angular;
        let list = nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown);
        for &g in &list {
            if self.geometry(g).kind != GeometryKind::LINE || self.g_nodes[g].fixed != FixedState::FIXED {
                continue;
            }
            self.record_line_reads(g, &[LineRead::Direction]);
            let Some(GeometryValue::Line { direction, .. }) = self.read_value(g) else {
                panic!("a fixed line of pseudo_fixed_lines_case_1 (0x9dcdc0) has a value");
            };
            let d = self.line_direction(g, direction);
            if angular > d.cross(Vec2::new(0.0, 1.0)).abs() {
                self.record_line_reads(g, &[LineRead::Direction]);
                let child = list.iter().any(|&n| self.geometry(n).frustum_reads);
                let free_line = list.iter().any(|&n| {
                    self.geometry(n).kind == GeometryKind::LINE && self.g_nodes[n].fixed != FixedState::FIXED
                });
                assert!(
                    !(child && free_line),
                    "the second loop of pseudo_fixed_lines_case_1 (0x9dcdc0) with a part child: task K.3"
                );
                return;
            }
        }
    }

    /// The guard of the reads of `DCM2_prune_constrained_to_fixed(unknown_list, D, system_dimension_list, false)`
    /// (0x4fc030, decompiled line 2026 of `prune_overconstrained`) for the part children of `p`. O(n).
    ///
    /// With a fixed g node (the global data +0 is not 0), the function makes a `DCM2_constrained_to_fixed`
    /// (0x4ef610) on the unknown list. Its `solve_equivalences` (0x4ef4e0) walks the identical, concentric, angled,
    /// and radius bonds of each node (`solve_equivalences_matching`, 0x4e03a0), and reads the geometries of these
    /// bonds. Measured with `gdb` in `cad_4945_30`: `DCM2_constrained_to_fixed::alignment_specified`
    /// (`DCM2_geometries_perpendicular`) and `solve_equiv_match` (`DCM2_gm_make_parallel`) read the direction of the
    /// part child of the fixed line 2, which has a PARALLEL to a free line. The records give no read here for these
    /// part children: a DISTANCE (`k3b_shared_fixed_line`), and an ANGLE to a line and a COINCIDENT with a point
    /// (`k2c_shared_fixed_line`). The port skips the body of the rule (refer to its row in the weight table of
    /// `prune_rules`), thus it has no such read.
    ///
    /// # Panics
    ///
    /// If the global data has a fixed g node and a part child with no cache of the unknown list has an active bond of
    /// a shape that is not measured: each bond that is not a DISTANCE, an ANGLE to a line, or a COINCIDENT with a
    /// point. The reads of `DCM2_constrained_to_fixed` for such a bond are not ported (task K.3).
    ///
    /// The analysis of the rule is in the module [`super::constrained_to_fixed`]: it has the constructor and the
    /// destructor with its help point reads, and the outer loop of `prune_redundant_constraints` behind a switch that
    /// is off. In the 602 CAD models that stop here, step 2 also reads the part children through the frustum
    /// (measured with `callgrind`: `line_point` in 32 of them, `line_direction` in 40). Open (task K.3): the marks of
    /// `prune_redundant_constraints`, thus their help point reads, have no port and no guard. Measured with `gdb` in
    /// the 14 COMSOL models of the generator (size 30) that differ at a `dimension_point` callback (the seeds 348,
    /// 454, 771, 1737, 2111, 3969, 4881, 4922, 8290, 9140, 16236, 17037, 17703, and 18807): each read comes from the
    /// destructor of `DCM2_constrained_to_fixed` (0x4d3c00, from 0x4fc15e). Its `reset_geometries` (0x4d3950) calls
    /// slot 17 of the dimension data (`reset_help_points(false, false)`, 0x37fe20, which calls `update_hp_cache`,
    /// 0x386960, for an end with a help object) for each node of the dimension list of the system (+104) with an
    /// integer +48 that is not 0, in the sequence of the list. Among other writers of the integer, the analysis writes
    /// these marks: `mark_single_bond_used` (0x4d4180) for each bond that solves a geometry, and bit 3 in
    /// `analyse_coincident` (0x4e6da0). Thus each d node with a help point that the analysis uses reads its help
    /// point. In seed 1737 `analyse_coincident` uses the COINCIDENT of the point 9 and the circle 2 (`DCM2_t_c_cp_1d`:
    /// the centre of the circle and the point are fixed), and `solve_simultaneous_case` uses the COINCIDENT
    /// constraints of the points 13 and 15 (each point is on the fixed circle and on a fixed line). The reads are the
    /// dimensions 14, 16, and 10.
    /// The CAD models that differ at `dimension_point_update` do not read in this rule. A guard that counts the
    /// freedoms that the bonds can give (with only the rigid r nodes, as `analyse_node` reads them) stops recorded
    /// scenarios that agree: `g1_zero_triangle_class_test`, `x2_comsol_mirror`, `b3_ellipse_point_radii`,
    /// `b3_point_ellipse_distance`, and `e2_p_node_term`. In `g1_zero_triangle_class_test` the count solves the point
    /// 11 (on the fixed line 6, with a non-rigid DISTANCE to the fixed point 25), but the original keeps +48 = 0 for
    /// it (measured at the entry of `reset_geometries`). An exact guard needs the solve rules of the analysis
    /// (`analyse_node`, 0x4f60c0, and `solve_simultaneous_case`, 0x4f2480).
    pub fn constrained_to_fixed_reads(&self, p: Id<Partition>) {
        if self.partitions[p].global_data.fixed == 0 {
            return;
        }
        let not_measured = self.no_cache_nodes(p).into_iter().any(|g| {
            self.active_bonds(g).iter().any(|&h| {
                let partner = self.geometry(self.other_node(h)).kind;
                !match self.d_nodes[self.bonds[h].d_node].kind {
                    ConstraintKind::DISTANCE => true,
                    ConstraintKind::ANGLE => partner == GeometryKind::LINE,
                    ConstraintKind::COINCIDENT => partner == GeometryKind::POINT,
                    _ => false,
                }
            })
        });
        assert!(
            !not_measured,
            "the reads of DCM2_constrained_to_fixed (0x4ef610) in DCM2_prune_constrained_to_fixed (0x4fc030) of a part \
             child with no cache and a bond that is not a DISTANCE, an ANGLE to a line, or a COINCIDENT with a point \
             are not ported: task K.3"
        );
    }

    /// The reads of slot 107 (`DCM2_d_node::satisfied`, 0x40f150) in `post_solve_satisfied` (0x63b640) for the d nodes
    /// of `p` with a part child at one end. O(d) in the d nodes.
    ///
    /// The function asks each d node with the status 11, from the head of the dimension list. The port does not
    /// measure the constraints (refer to `System::post_solve_satisfied`), thus it records only the reads of the part
    /// child that the probe measures:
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
    /// For a d node of a different type with a part child at one end, or with a geometry that is not a point at the
    /// other end (task K.3).
    pub fn satisfied_reads(&self, p: Id<Partition>) {
        const DISTANCE: i32 = 0;
        const COINCIDENT: i32 = 6;
        let measure = [
            LineRead::Direction,
            LineRead::Point,
            LineRead::Point,
            LineRead::Direction,
        ];
        let root = [LineRead::Direction, LineRead::Point];
        let dimensions = self.partitions[p].dimensions;
        for d in nodes_of(&self.d_nodes, &self.d_lists, dimensions) {
            let node = &self.d_nodes[d];
            if node.status != 11 {
                continue;
            }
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
                match node.kind.0 {
                    DISTANCE => {
                        self.record_line_reads(g, &measure);
                        self.record_line_reads(g, &root);
                    }
                    COINCIDENT => self.record_line_reads(g, &measure),
                    kind => panic!(
                        "the reads of satisfied (0x40f150) of the type {kind} with a part child are not measured: task K.3"
                    ),
                }
            }
        }
    }

    /// Make sure that a part child is a fixed line: the shape that the probe measures.
    fn assert_fixed_line(&self, g: Id<GNode>, function: &str) {
        assert!(
            self.geometry(g).kind == GeometryKind::LINE && self.g_nodes[g].fixed == FixedState::FIXED,
            "the reads of {function} for a part child that is not a fixed line: task K.3"
        );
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
        s.effectively_fixed_reads(p1, true);
        s.pseudo_fixed_line_reads(p1);
        // The line in P2 has a cache: no callback.
        s.type_class_reads(p2);
        s.effectively_fixed_reads(p2, true);
        s.pseudo_fixed_line_reads(p2);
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
        s.effectively_fixed_reads(p1, false);
        s.send_frustum_reads();
        let (p, d) = ("line_point(1)", "line_direction(1)");
        assert_eq!(s.app.take_log(), [d, d, p, d]);
    }

    #[test]
    fn the_measure_of_a_distance_to_a_part_child_reads_six_values() {
        let (mut s, p1, _, d11) = shared_line();
        s.satisfied_reads(p1);
        s.send_frustum_reads();
        assert!(
            s.app.take_log().is_empty(),
            "a d node with a status other than 11 is not measured"
        );
        s.d_nodes[d11].status = 11;
        s.satisfied_reads(p1);
        s.send_frustum_reads();
        let (p, d) = ("line_point(1)", "line_direction(1)");
        assert_eq!(s.app.take_log(), [d, p, p, d, d, p]);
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
