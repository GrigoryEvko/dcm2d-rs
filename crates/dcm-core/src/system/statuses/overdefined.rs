//! The over-defined path of `process_statuses` (0x6480f0): the selection of the constraint loops and the angle
//! loops (notes section 74.3).
//!
//! The port makes no constraint loop. Each constructor of `DCM2_constraint_loop` (0x316480, 0x3163b0, 0x317620) puts
//! the loop into the loop list of its partition (+256). The callers of the constructors are in the parts of the
//! resolve that the port does not have (conics, ellipses, symmetries, equal distances, ic nodes, and diamonds), or in
//! a branch that the port does not reach (the rigid pair stack of `partition_equal_radii`, 0x48fe00). The port keeps no
//! loop list. Two loops of the original are known: the loops of an equal distance, and the loop that slot 89 of a
//! SYMMETRIC d node (0x413700) makes when `collect_constraint_loops(0)` is true. `set_loop_statuses` stops for them.
//! `gdb` measured no call of the three constructors in `x2_comsol_spline` and in `b3_comsol_spline`: the
//! `InterpolationCurve` of x2 makes no constraint loop.
//!
//! The manager globals bytes +29 and +30 and the partition byte +3274 are 0: the constructors (0x5a6ba0 and
//! 0x63ed40) write 0, and the port has no writer. Manager slot 21 (`configuring_state`) is the base function, thus
//! the manager is not in the configuring state.

pub mod one_point;

use std::collections::BTreeSet;

use dcm_frustum::app::Application;

use super::super::nodes::DNode;
use super::super::{Partition, System};
use crate::model::arena::Id;
use crate::model::list::{NodeList, nodes_of};
use crate::options::keys;

/// The key of option 17302 (`FV73_OD_STATUSES`, default 1).
const V73_OD_STATUSES: i32 = 17302;
/// The key of option 1000550 (`FEARLY_X2D_OD_STATUSES`, default 1).
const EARLY_X2D_OD_STATUSES: i32 = 1_000_550;
/// The key of option 1038700 (`FX2D_CONSTRAINT_LOOPS_PHASE_2`, default 0).
const X2D_CONSTRAINT_LOOPS_PHASE_2: i32 = 1_038_700;
/// The public d status `D_OVER_DEFINED`.
const D_OVER_DEFINED: i32 = 3;
/// The property bit (+284) that `process_overdefined_angle_loops` reads: the internal types 4 and 5.
const ANGLE_LOOP_PROPERTY: i32 = 8;
/// The bond type of `process_overdefined_angle_loops`: the bit of [`ANGLE_LOOP_PROPERTY`].
const ANGLE_BOND_TYPE: u32 = 3;
/// The bit 1 of the d node flag word +296: the d node is between two fixed geometries.
const D_BETWEEN_FIXED: u32 = 2;
/// The public g status `G_OVER_DEFINED`.
const G_OVER_DEFINED: i32 = 3;

/// The algorithm that `DCM2_constraint_loop_list::set_statuses()` (0x31bf10) selects.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum LoopAlgorithm {
    /// `old_algorithm` (0x319750): it runs only if the loop list has a head
    Old,
    /// `new_algorithm` (0x31bc10)
    New,
    /// `algorithm_three` (0x31bd50): only for the manager globals byte +29
    Three,
}

impl<F: Application> System<F> {
    /// `DCM2_idimension_system::use_constraint_loops_for_od_statuses()` (0x3162d0). O(1).
    ///
    /// The result is `true` for the manager globals byte +30, for option 1038100 (`FX2D_BEHAVIOUR`), or for the
    /// partition byte +3274. Else, if manager slot 21 (`configuring_state`) gives 0, the result is option 1000550
    /// (`FEARLY_X2D_OD_STATUSES`). The two bytes are 0 and the manager is not configuring, thus the result is
    /// option 1038100 or option 1000550. The default is `true`, and the notes section 74.3 tells the opposite.
    #[must_use]
    pub fn use_constraint_loops_for_od_statuses(&self) -> bool {
        let options = &self.globals.options;
        options.flag(keys::X2D_BEHAVIOUR) || options.flag(EARLY_X2D_OD_STATUSES)
    }

    /// `DCM2_idimension_system::collect_constraint_loops(a1) const` (0x316130): `true` if the loops of the kind `a1`
    /// are permitted. The function makes no loop. O(1).
    ///
    /// 1. The last command (+2800) 8 or 9 gives `false`. Option 17302 (`FV73_OD_STATUSES`) 0 gives `false`.
    /// 2. Without option 1038700 (`FX2D_CONSTRAINT_LOOPS_PHASE_2`): option 1038100 gives `a1 <= 1`. Else option
    ///    1000550 gives `a1 == 0`, and its absence gives `false`.
    /// 3. With option 1038700: `a1 <= 1`, and for `a1 == 2` the byte +30 or option 1038700, thus `true`.
    ///
    /// The compares of `a1` are signed.
    #[must_use]
    pub fn collect_constraint_loops(&self, p: Id<Partition>, a1: i32) -> bool {
        let options = &self.globals.options;
        if matches!(self.partitions[p].last_command, 8 | 9) || !options.flag(V73_OD_STATUSES) {
            return false;
        }
        if !options.flag(X2D_CONSTRAINT_LOOPS_PHASE_2) {
            if options.flag(keys::X2D_BEHAVIOUR) {
                return a1 <= 1;
            }
            return options.flag(EARLY_X2D_OD_STATUSES) && a1 == 0;
        }
        a1 <= 2
    }

    /// The selection of `DCM2_constraint_loop_list::set_statuses()` (0x31bf10). O(1).
    ///
    /// The byte +29 gives [`LoopAlgorithm::Three`]. The last command 8 or 9, or option 17302 at 0, gives
    /// [`LoopAlgorithm::Old`]. Then the byte +3274, the byte +30, or option 1038700 gives [`LoopAlgorithm::New`]. Each
    /// other path gives [`LoopAlgorithm::Old`]. The path without option 1038100 reads option 1000550, but the jump at
    /// 0x31c0b9 ignores the value.
    #[must_use]
    pub fn select_loop_algorithm(&self, p: Id<Partition>) -> LoopAlgorithm {
        let options = &self.globals.options;
        if matches!(self.partitions[p].last_command, 8 | 9) || !options.flag(V73_OD_STATUSES) {
            return LoopAlgorithm::Old;
        }
        if options.flag(X2D_CONSTRAINT_LOOPS_PHASE_2) {
            LoopAlgorithm::New
        } else {
            LoopAlgorithm::Old
        }
    }

    /// `DCM2_constraint_loop_list::set_statuses()` (0x31bf10) on the loop list of the partition (+256). The result is
    /// the selected algorithm. O(1).
    ///
    /// `old_algorithm` (0x319750) runs only on a loop list with a head, and the port keeps no loop list (refer to the
    /// module text). Thus [`LoopAlgorithm::Old`] has no effect.
    ///
    /// # Panics
    ///
    /// For `new_algorithm` (option 1038700) and `algorithm_three`: task K.2. For the loops of an equal distance and
    /// of a symmetry star: task B.4.
    pub fn set_loop_statuses(&mut self, p: Id<Partition>) -> LoopAlgorithm {
        let algorithm = self.select_loop_algorithm(p);
        assert!(
            algorithm == LoopAlgorithm::Old,
            "{algorithm:?} of DCM2_constraint_loop_list::set_statuses (0x31bf10) comes with task K.2"
        );
        assert!(
            self.partitions[p].plan.equal_distance_loops.is_empty(),
            "old_algorithm (0x319750) on the loops of an equal distance comes with task B.4"
        );
        assert!(
            self.partitions[p].plan.lock_loops.is_empty(),
            "old_algorithm (0x319750) on the loop of a lock direction comes with the task of the locks (X.5 c)"
        );
        assert!(
            self.partitions[p].plan.zero_triangle_loops.is_empty(),
            "old_algorithm (0x319750) on the loop of a zero triangle comes with task B.5"
        );
        assert!(
            self.partitions[p].plan.directed_loops.is_empty(),
            "old_algorithm (0x319750) on the loop of a directed distance comes with task B.4 (part p)"
        );
        assert!(
            self.partitions[p].plan.circle_on_line_loops.is_empty(),
            "old_algorithm (0x319750) on the loop of implied_circle_on_line_1 (0x9e6900) comes with task B.5"
        );
        assert!(
            self.partitions[p].plan.concentric_point_loops.is_empty(),
            "old_algorithm (0x319750) on the loop of DCM2_imply_identical_concentric_points (0xa3ed10) comes with \
             task G.7"
        );
        assert!(
            self.partitions[p].plan.identical_circle_loops.is_empty(),
            "old_algorithm (0x319750) on the loop of DCM2_prune_implied_identical_circles (0xa3bd00) comes with task \
             X.4"
        );
        assert!(
            self.partitions[p].plan.identical_ellipse_loops.is_empty(),
            "old_algorithm (0x319750) on the loop of DCM2_imply_identical_ellipses (0xa36ab0) comes with task B.4"
        );
        assert!(
            self.partitions[p].plan.copy_bond_loops.is_empty(),
            "old_algorithm (0x319750) on the loop of copy_bond (0x9b52f0) comes with task B.5"
        );
        assert!(
            self.partitions[p].plan.symmetry_ladder_loops.is_empty(),
            "old_algorithm (0x319750) on the loop of DCM2_symmetry_ladder::propagate_ladder (0xa9e600) comes with task \
             B.4"
        );
        assert!(
            self.partitions[p].plan.zero_diamond_loops.is_empty(),
            "old_algorithm (0x319750) on the loop of impose_coincidents_from_stacks (0x37bbf0) comes with task G.7"
        );
        assert!(
            self.partitions[p].plan.pseudo_fixed_line_loops.is_empty(),
            "old_algorithm (0x319750) on the loop of pseudo_fixed_lines_case_1 (0x9dcdc0) comes with task K.3"
        );
        assert!(
            !self.symmetry_star_loop(p),
            "old_algorithm (0x319750) on the loop of a symmetry star comes with task B.4"
        );
        self.stop_at_ert_star_loop(p);
        algorithm
    }

    /// `DCM2_v_node_list::any_overdefined(false) const` (0x72fb00) on a d list: a node has the public status 3
    /// (`D_OVER_DEFINED`, +216). O(n).
    #[must_use]
    pub fn any_overdefined_d(&self, list: Id<NodeList<DNode>>) -> bool {
        nodes_of(&self.d_nodes, &self.d_lists, list)
            .into_iter()
            .any(|d| self.d_nodes[d].status == D_OVER_DEFINED)
    }

    /// `DCM2_idimension_system::any_overdefined(false)` (0x535800): a d node of the dimension list (+104) or an r node
    /// of the radius list (+160) has the public status 3 (`D_OVER_DEFINED`, +216), or the unresolved list (+80) is
    /// not empty. The equation list (+184) of the port is empty. O(n).
    ///
    /// The argument `true` reads the internal status 1, 2, or 3 (`DCM2_s_node::status`), but `process_statuses` gives
    /// `false`.
    #[must_use]
    pub fn any_overdefined(&self, p: Id<Partition>) -> bool {
        let partition = &self.partitions[p];
        self.any_overdefined_d(partition.dimensions)
            || !self.g_lists[partition.unresolved].is_empty()
            || partition.radii.is_some_and(|radii| {
                nodes_of(&self.r_nodes, &self.r_lists, radii)
                    .into_iter()
                    .any(|r| self.r_nodes[r].status == D_OVER_DEFINED)
            })
    }

    /// `DCM2_idimension_system::process_overdefined_angle_loops()` (0x634040). O(n + b) for each find, and the walk
    /// of the dimension list (+104) is O(n).
    ///
    /// 1. Each d node of the dimension list from the head that has no flag gets the flag (a new `DCM2_flag`).
    /// 2. A d node with the property bit 3 (byte +284) gets [`Self::find_one_point_components`] of the g node of its
    ///    first bond with the bond type 3.
    /// 3. For each component of each list, in the order of the lists: each d node, from the top of the stack of the
    ///    component, gets the flag. The component is over-defined if one of its d nodes has the public status 3
    ///    (`D_OVER_DEFINED`, +216) and no bit 1 in the flag word +296.
    /// 4. Each d node of an over-defined component, from the top, gets slot 43 (`set_output_status(3, null)`,
    ///    [`Self::set_d_output_status`]). Then the g nodes of its first and its second bond get slot 68
    ///    (`set_output_status(3)`, [`Self::set_output_status`]).
    /// 5. The two d lists (+104, +144) lose the flag (slot 4).
    ///
    /// Measured with `gdb` in step 62 of `c8_over_defined_rectangle`: one find from line 5 (the PARALLEL 20). Only the
    /// component of the PERPENDICULAR 22 (the status 3) is over-defined. Slot 43 is `DCM2_v_node::set_output_status`
    /// (0xb854d0), and slot 68 is `DCM2_g_node::set_output_status` (0x2771c0). The four statuses are 3 before the calls.
    ///
    /// # Panics
    ///
    /// Where [`Self::find_one_point_components`] panics.
    pub fn process_overdefined_angle_loops(&mut self, p: Id<Partition>) {
        let dimensions = self.partitions[p].dimensions;
        let mut flagged = BTreeSet::new();
        for d in nodes_of(&self.d_nodes, &self.d_lists, dimensions) {
            if !flagged.insert(d) || self.d_nodes[d].properties & ANGLE_LOOP_PROPERTY == 0 {
                continue;
            }
            let first = self.bonds[self.d_nodes[d].bonds[0]].g_node;
            for list in self.find_one_point_components(first, ANGLE_BOND_TYPE) {
                for component in list.components {
                    let mut over_defined = false;
                    for &x in component.d_nodes.iter().rev() {
                        let node = &self.d_nodes[x];
                        if node.status == D_OVER_DEFINED && node.flags & D_BETWEEN_FIXED == 0 {
                            over_defined = true;
                        }
                        flagged.insert(x);
                    }
                    if !over_defined {
                        continue;
                    }
                    for &x in component.d_nodes.iter().rev() {
                        self.set_d_output_status(x, D_OVER_DEFINED);
                        let ends = self.d_nodes[x].bonds.map(|h| self.bonds[h].g_node);
                        for g in ends {
                            self.set_output_status(g, G_OVER_DEFINED);
                        }
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;

    /// A system with two points and one distance in the main partition.
    fn two_points() -> (System<TestApp>, Id<DNode>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Point([1.0, 0.0]));
        app.dimensions.insert(9, (dcm_types::enums::DType::Distance, 1.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let d = s.add_d(AppPtr::from_addr(9), g1, g2).expect("a distance");
        (s, d)
    }

    #[test]
    fn the_defaults_use_the_loops_of_the_kind_0_and_the_old_algorithm() {
        let (mut s, _) = two_points();
        let main = s.main;
        assert!(s.use_constraint_loops_for_od_statuses());
        let kinds = [0, 1, 2].map(|a1| s.collect_constraint_loops(main, a1));
        assert_eq!(kinds, [true, false, false]);
        assert_eq!(s.set_loop_statuses(main), LoopAlgorithm::Old);
        // The last command 8 stops the loops.
        s.partitions[main].last_command = 8;
        assert!(!s.collect_constraint_loops(main, 0));
        s.partitions[main].last_command = 0;
        // Option 1038100 permits the kinds 0 and 1, and option 1038700 the three kinds.
        s.globals.options.set_key(keys::X2D_BEHAVIOUR, 1, || false);
        assert_eq!(
            [0, 1, 2].map(|a1| s.collect_constraint_loops(main, a1)),
            [true, true, false]
        );
        s.globals.options.set_key(X2D_CONSTRAINT_LOOPS_PHASE_2, 1, || false);
        assert_eq!(
            [0, 2, 3].map(|a1| s.collect_constraint_loops(main, a1)),
            [true, true, false]
        );
        assert_eq!(s.select_loop_algorithm(main), LoopAlgorithm::New);
        // Option 1000550 off and option 1038100 off: no loops.
        s.globals.options.set_key(X2D_CONSTRAINT_LOOPS_PHASE_2, 0, || false);
        s.globals.options.set_key(keys::X2D_BEHAVIOUR, 0, || false);
        s.globals.options.set_key(EARLY_X2D_OD_STATUSES, 0, || false);
        assert!(!s.use_constraint_loops_for_od_statuses());
        assert!(!s.collect_constraint_loops(main, 0));
    }

    #[test]
    #[should_panic(expected = "New of DCM2_constraint_loop_list::set_statuses (0x31bf10) comes with task K.2")]
    fn the_new_algorithm_stops() {
        let (mut s, _) = two_points();
        let main = s.main;
        s.globals.options.set_key(X2D_CONSTRAINT_LOOPS_PHASE_2, 1, || false);
        s.set_loop_statuses(main);
    }

    #[test]
    fn any_overdefined_reads_the_public_status_and_the_unresolved_list() {
        let (mut s, d) = two_points();
        let main = s.main;
        assert!(!s.any_overdefined(main));
        // The internal status 3 is not read.
        s.d_nodes[d].s_status = [3; 3];
        assert!(!s.any_overdefined(main));
        s.d_nodes[d].status = D_OVER_DEFINED;
        assert!(s.any_overdefined(main));
        assert!(s.any_overdefined_d(s.partitions[main].dimensions));
        s.d_nodes[d].status = 11;
        let g = s.d_nodes[d].bonds.map(|h| s.bonds[h].g_node)[0];
        let unresolved = s.partitions[main].unresolved;
        crate::model::list::move_to_list(&mut s.g_nodes, &mut s.g_lists, g, Some(unresolved), None);
        assert!(s.any_overdefined(main));
    }

    #[test]
    fn a_component_with_no_over_defined_d_node_keeps_the_statuses() {
        let (mut s, d) = two_points();
        let main = s.main;
        s.d_nodes[d].properties = ANGLE_LOOP_PROPERTY;
        s.d_nodes[d].status = 11;
        let ends = s.d_nodes[d].bonds.map(|h| s.bonds[h].g_node);
        s.process_overdefined_angle_loops(main);
        assert_eq!(s.d_nodes[d].status, 11);
        assert!(ends.iter().all(|&g| s.g_nodes[g].status == 0));
    }

    /// The angle lines of `c8_over_defined_rectangle` in the main dimension list, with the statuses of step 62: the
    /// PERPENDICULAR 22 has the status 3. Its component gets the writes. The flag word +296 with the bit 1 stops them.
    #[test]
    fn the_over_defined_perpendicular_gives_its_two_lines_the_status_3() {
        for between_fixed in [false, true] {
            let (mut s, [l5, l6, l7, l8], [d20, d21, d22]) = one_point::tests::angle_lines();
            let main = s.main;
            s.d_nodes[d20].status = 11;
            s.d_nodes[d21].status = 11;
            s.d_nodes[d22].status = D_OVER_DEFINED;
            if between_fixed {
                s.d_nodes[d22].flags |= D_BETWEEN_FIXED;
            }
            s.process_overdefined_angle_loops(main);
            let statuses = [l5, l6, l7, l8].map(|g| s.g_nodes[g].status);
            let expected = if between_fixed { [0; 4] } else { [3, 3, 0, 0] };
            assert_eq!(statuses, expected);
            assert_eq!([d20, d21, d22].map(|d| s.d_nodes[d].status), [11, 11, 3]);
        }
    }

    /// A partition as `n3_angle_lines_numerical` after `resolve_more`: the point 1 in the unresolved list, the
    /// distance 9 with the internal status 11 in the dimension list, and the coincident 8 with the internal status 1
    /// (`UNRESOLVED`) in the system dimension list. The result is (s, distance, coincident).
    fn over_defined(unresolved: bool) -> (System<TestApp>, Id<DNode>, Id<DNode>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Point([1.0, 0.0]));
        app.dimensions.insert(9, (dcm_types::enums::DType::Distance, 1.0));
        app.dimensions.insert(8, (dcm_types::enums::DType::Coincident, 0.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let d = s.add_d(AppPtr::from_addr(9), g1, g2).expect("a distance");
        let e = s.add_d(AppPtr::from_addr(8), g1, g2).expect("a coincident");
        let main = s.main;
        let system = s.partitions[main].system_dimensions;
        crate::model::list::move_to_list(&mut s.d_nodes, &mut s.d_lists, e, Some(system), None);
        s.d_nodes[d].s_status = [11; 3];
        s.d_nodes[e].s_status = [1; 3];
        if unresolved {
            let list = s.partitions[main].unresolved;
            crate::model::list::move_to_list(&mut s.g_nodes, &mut s.g_lists, g1, Some(list), None);
        }
        s.app.take_log();
        (s, d, e)
    }

    #[test]
    fn the_over_defined_path_writes_the_system_dimension_list() {
        let (mut s, d, e) = over_defined(true);
        let main = s.main;
        assert!(!s.process_statuses(main, 0));
        assert_eq!((s.d_nodes[d].status, s.d_nodes[e].status), (11, D_OVER_DEFINED));
        assert!(s.app.take_log().is_empty());
    }

    /// With the property bit 3 on the distance only, the find gives one component and no status changes. With the bit
    /// 3 also on the coincident, the two d nodes make a loop between the two points, thus the find stops at the back
    /// edge.
    #[test]
    #[should_panic(
        expected = "a bond to a g node of the level 1 in find_one_point_splits (0x76b550) comes with task K.2"
    )]
    fn the_over_defined_path_reaches_the_angle_loops() {
        let (mut s, d, e) = over_defined(true);
        s.d_nodes[d].properties |= ANGLE_LOOP_PROPERTY;
        let main = s.main;
        assert!(!s.process_statuses(main, 0));
        assert_eq!((s.d_nodes[d].status, s.d_nodes[e].status), (11, D_OVER_DEFINED));
        let (mut s, d, e) = over_defined(true);
        s.d_nodes[d].properties |= ANGLE_LOOP_PROPERTY;
        s.d_nodes[e].properties |= ANGLE_LOOP_PROPERTY;
        s.process_statuses(main, 0);
    }

    #[test]
    fn the_angle_loops_need_an_over_defined_partition_at_the_start() {
        // The public statuses are 0 at the start, thus the system d node with the status 3 after the output does
        // not start the angle loops. The pass 1 of tidy_up does not start them either.
        let (mut s, d, e) = over_defined(false);
        s.d_nodes[d].properties |= ANGLE_LOOP_PROPERTY;
        let main = s.main;
        assert!(!s.process_statuses(main, 0));
        assert_eq!(s.d_nodes[e].status, D_OVER_DEFINED);
        let (mut s, d, _) = over_defined(true);
        s.d_nodes[d].properties |= ANGLE_LOOP_PROPERTY;
        let main = s.main;
        assert!(!s.process_statuses(main, 1));
    }

    /// The solve of `n3_angle_lines_numerical` gives the state that `gdb` measured in the original at the call of
    /// `process_overdefined_angle_loops`: the fixed line 1 and the fixed point 4 in the unresolved list, one
    /// coincident with the internal status 1 and the public status 3 in the system dimension list, the public status 1
    /// (`D_BETWEEN_FIXED`) for the coincident 13, and 11 for the other d nodes.
    #[test]
    fn the_solve_of_the_numeric_model_reaches_the_angle_loops() {
        use dcm_types::enums::{DType, SolvingMode};
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Line([0.0, 0.0], [1.0, 0.0])),
            (2, Shape::Line([1.0, 1.0], [0.8, 0.6])),
            (3, Shape::Point([1.0, 1.0])),
            (4, Shape::Point([0.0, 0.0])),
        ]);
        let dims = [
            (10, DType::Angle, 0.5, 1, 2),
            (11, DType::Coincident, 0.0, 3, 2),
            (12, DType::Distance, 2.0, 3, 1),
            (13, DType::Coincident, 0.0, 4, 1),
            (14, DType::Distance, 3.0, 4, 3),
        ];
        app.dimensions.extend(dims.iter().map(|&(a, t, v, _, _)| (a, (t, v))));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        s.globals.all_numerical = true;
        let g: Vec<_> = (1..=4)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        let d: Vec<_> = dims
            .iter()
            .map(|&(a, _, _, g1, g2)| {
                s.add_d(AppPtr::from_addr(a), g[g1 - 1], g[g2 - 1])
                    .expect("a dimension")
            })
            .collect();
        s.fix(g[0]);
        s.fix(g[3]);
        s.re_evaluate(true, SolvingMode::StandardSolve);
        let p = s
            .partition_list
            .iter()
            .copied()
            .find(|&p| !s.g_lists[s.partitions[p].unresolved].is_empty())
            .expect("a partition with unresolved nodes");
        let unresolved = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[p].unresolved);
        assert_eq!(unresolved.len(), 2);
        assert!(unresolved.contains(&g[0]) && unresolved.contains(&g[3]));
        let system = nodes_of(&s.d_nodes, &s.d_lists, s.partitions[p].system_dimensions);
        assert_eq!(system.len(), 1);
        assert_eq!(
            (s.d_nodes[system[0]].s_status[0], s.d_nodes[system[0]].status),
            (1, D_OVER_DEFINED)
        );
        let statuses: Vec<i32> = d.iter().map(|&x| s.d_nodes[x].status).collect();
        assert_eq!(statuses, [11, 11, 11, 1, 11]);
        assert!(s.any_overdefined_d(s.partitions[p].system_dimensions));
    }

    /// A well-defined member and the numeric node itself do not ask `well_defined`. An under-defined member asks it:
    /// the subdiagram has two fixed neighbours, thus the state becomes 1 and the status stays. The state 0 gives the
    /// status 12, which stops the port.
    #[test]
    #[should_panic(expected = "the status 12 after DCM2_subdiagram::well_defined (0xaae150)")]
    fn an_under_defined_numeric_member_asks_well_defined() {
        use crate::numeric::params::SubResolvabilityParameters;
        use crate::numeric::subdiagram::Subdiagram;
        let (mut s, [_, l2, p3, _], _) = crate::numeric::subdiagram::tests::free_angle_lines();
        let main = s.main;
        let mut sub = Subdiagram::new(l2, false);
        let mut params = SubResolvabilityParameters::global(true, false, false);
        assert_eq!(s.subdiagram_resolvable(&mut sub, &mut params, true, None), 1);
        let node = s.new_numerical_g_node(main, sub);
        let (resolved, unknown) = (s.partitions[main].resolved, s.partitions[main].unknown);
        s.subdiagram_resolve(main, node, resolved, unknown);
        let state = |s: &System<TestApp>| s.g_nodes[node].subdiagram.as_ref().map(|x| x.well_defined_state);
        s.set_g_status(p3, 12);
        s.numeric_status_corrections(&[p3, node]);
        assert_eq!(state(&s), Some(2));
        s.set_g_status(p3, 13);
        s.numeric_status_corrections(&[p3]);
        assert_eq!((state(&s), s.s_status(p3)), (Some(1), 13));
        if let Some(sub) = s.g_nodes[node].subdiagram.as_mut() {
            sub.well_defined_state = 0;
        }
        s.numeric_status_corrections(&[p3]);
    }
}
