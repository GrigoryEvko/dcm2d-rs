//! The rule `DCM2_prune_part_pins(system_dimension_list, n, global)` (0x84edf0, decompiled line 1937 of
//! `prune_overconstrained`, task B.4): the prune of the components of the pattern stars that a pin makes redundant.
//! The argument n is the PATTERNED count (global data +80) plus the count of the type 30 (+168). The caller does not
//! read the result.
//!
//! 1. The rule returns `false` at once if n is 0.
//! 2. Each star d node of `system_dimension_list` (from the head) with an active first bond and the type 42, 64, or
//!    65 gives its pin hub (slot 289). Each hub goes one time onto a stack (a `DCM2_auto_reset_flag`). Only the star
//!    d node on the hub itself goes on: refer to [`System::prune_part_pin`].
//! 3. `DCM2_prune_cp_angle_parts(stack)` (0x7dc720) and `DCM2_prune_rt_angle_parts(stack)` (0x951b70): refer to
//!    [`System::guard_cp_angle_parts`] and [`System::guard_rt_angle_parts`].
//! 4. Each hub of the stack (from the top) gets the centre test of [`System::prune_part_centres`].
//!
//! # The measured path (`gdb`)
//!
//! In `x2_comsol_pattern` the rule runs 20 times. In the calls 1 to 9, 11, and 14 the count n is 0. In each other
//! call, the star d node on each linear pattern hub of the stars of two lines (the two directed distances of each
//! solve) gets the prune of its angle component: the two ends are not fixed, and the first end is a line. Thus the
//! rows of the three star d nodes go from 2 to 1. In the sixth solve (step 1219) these are the stars of c283 (the
//! hub g75, the lines g73 and g74) and c273 (the hub g72, the line g70). The star of the point g12 (the hub g54) and
//! of the points of the Array have no prune: a point is not an angular geometry. The 18 angle prunes are the only
//! calls of a graph function in the rule (measured with a breakpoint on the prune functions of the stars and of the d
//! nodes, on `make_constraint`, `make_passive`, `passify`, and `erase`).
//!
//! `p4_circular_pattern`, `p4_linear_pattern`, `p4_linear_pattern_numeric`, and `t4_patterns` give the same path
//! with one star of two points, with no prune. The circular hub of `p4_circular_pattern` (+540 = 0) gets the loop of
//! `DCM2_prune_cp_angle_parts`, but its first end is a point. In each measured call, the centre test of the part 4
//! gives one candidate for each hub of a point star, and no prune.
//!
//! In `p4_relative_transform` (two calls with n = 3 and 2) the pins are the star d nodes of two EQUAL_RELATIVE_TRANSFORM
//! stars of points (the types 64 and 65) with the relative transform hub g8 (the type 26). The two pins of the type 65
//! are on the hub, but the type 26 gives no prune. `DCM2_prune_rt_angle_parts` reads the hub and acts on nothing,
//! and the centre test gives one candidate for each of the two pins. No graph function runs.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::system::nodes::{DNode, GNode};
use crate::system::pattern_star::PATTERN_STAR_D;
use crate::system::rigid_star::RigidStarData;
use crate::system::{Partition, System};

/// The bits of the geometry types of `DCM2_g_node::a_concentric_geometry` (0x5913b0): the types 0, 2, 3, 12, and 17
const CONCENTRIC_TYPE_BITS: u32 = 0x2_100D;
/// The bond type 1 of the two calls of `store_bonds_along` in the centre test (bit 1 of d +284)
const ALONG_1: u32 = 1;
/// The internal status 2 (`DCM2_s_node::status`) of a hub that the loop of `DCM2_prune_cp_angle_parts` skips, and of
/// a pin of a relative transform hub that the centre test skips
const STATUS_2: i32 = 2;

/// `DCM2_g_node::a_concentric_geometry()` (0x5913b0): the type (compared as an unsigned value) is 17 or less, and its
/// bit is in 0x2100D. O(1).
fn a_concentric_geometry(kind: GeometryKind) -> bool {
    u32::try_from(kind.0).is_ok_and(|t| t <= 17 && (CONCENTRIC_TYPE_BITS >> t) & 1 != 0)
}

impl<F: Application> System<F> {
    /// `DCM2_prune_part_pins(system_dimension_list, n, global)` (0x84edf0) for the partition `p`. The result is `true`
    /// if a star loses its angle component. Refer to the module doc. O(d + h·b²) for d d nodes of the list, h hubs,
    /// and b bonds of the sets of the ends.
    ///
    /// # Panics
    ///
    /// For a pin with no hub (the original reads a null node), and as [`Self::prune_part_pin`],
    /// [`Self::guard_cp_angle_parts`], [`Self::guard_rt_angle_parts`], and [`Self::prune_part_centres`].
    pub(in crate::system) fn prune_part_pins(&mut self, p: Id<Partition>) -> bool {
        let data = self.partitions[p].global_data;
        if data.patterned.wrapping_add(data.type_30) == 0 {
            return false;
        }
        let list = self.partitions[p].system_dimensions;
        let mut hubs = Vec::new();
        let mut flagged = HashSet::new();
        let mut result = false;
        for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
            let h1 = self.d_nodes[d].bonds[0];
            let kind = self.d_nodes[d].kind;
            let pin = kind == PATTERN_STAR_D
                || kind == ConstraintKind::EQUAL_RELATIVE_TRANSFORM_END
                || kind == ConstraintKind::EQUAL_RELATIVE_TRANSFORM_CEN;
            if self.bonds[h1].passive || !pin {
                continue;
            }
            let hub = self
                .pin_hub_of_d(d)
                .unwrap_or_else(|| panic!("slot 289 (pin_hub) of the star d node {d:?} gives no hub"));
            if flagged.insert(hub) {
                hubs.push(hub);
            }
            if hub == self.bonds[h1].g_node {
                result |= self.prune_part_pin(d, hub);
            }
        }
        self.guard_cp_angle_parts(&hubs);
        result |= self.guard_rt_angle_parts(&hubs);
        for &hub in hubs.iter().rev() {
            self.prune_part_centres(hub);
        }
        result
    }

    /// The star of a pin `d` (slot 279): a pattern star for the type 42, or an equal relative transform star for the
    /// types 64 and 65. O(1).
    ///
    /// # Panics
    ///
    /// If `d` is not a star d node of one of these stars.
    fn part_pin_star(&self, d: Id<DNode>) -> Id<GNode> {
        self.pattern_star_of_d(d)
            .or_else(|| self.ert_star_of_d(d))
            .unwrap_or_else(|| panic!("the d node {d:?} of a pin of DCM2_prune_part_pins (0x84edf0) has no star"))
    }

    /// The component data of the rigid star of a pin (slots 303 and 304, `DCM2_rigid_star_d_node`, read it). O(1).
    ///
    /// # Panics
    ///
    /// As [`Self::part_pin_star`].
    fn part_pin_component(&self, d: Id<DNode>) -> RigidStarData {
        let star = self.part_pin_star(d);
        self.g_nodes[star]
            .rigid_star
            .expect("a pattern star is a rigid star (+552)")
    }

    /// The step of the loop of 0x84edf0 for the star d node `d` on its hub `hub` (decompiled lines 154 to 205). The
    /// result is the result of the prune. O(n + b) in the identicals of the two ends.
    ///
    /// - A linear pattern hub (the type 16): let E1 and E2 be the two ends of the star (`gact_node` and `goth_node` of
    ///   slot 291). The star stays if E1 is a line, E1 and E2 have a fixed set (`DCM2_g_node::fixed_set`, 0x5e6aa0),
    ///   and `rigid_value` of the hub is `true`. It also stays if E1 is a point or a circle (the type with no bit 1 is
    ///   0) and E1 and E2 have a fixed set. Else, if E1 (slot 282) is an angular geometry, slot 268
    ///   (`prune_angle_component`, 0x9cb610) prunes the angle component of the star
    ///   ([`Self::prune_rigid_star_angle_component`]).
    /// - A circular pattern hub (the type 17): only an ellipse E1 that is concentric with the reference of the hub
    ///   (slot 369) goes on, to slot 267 (`prune_centre_component`).
    ///
    /// # Panics
    ///
    /// For a line E1 with two fixed ends (`DCM2_pattern_node::rigid_value`, 0x7a06f0) and for the ellipse of a
    /// circular hub (`prune_centre_component`): task B.4. No scenario gives them.
    fn prune_part_pin(&mut self, d: Id<DNode>, hub: Id<GNode>) -> bool {
        let star = self.part_pin_star(d);
        let gact = self.gact_node(star);
        match self.geometry(hub).kind {
            GeometryKind::LINEAR_PATTERN => {
                let goth = self.goth_node(star);
                let fixed = self.fixed_set_node(gact, None).is_some() && self.fixed_set_node(goth, None).is_some();
                let kind = self.geometry(gact).kind.0;
                let stays = if kind == GeometryKind::LINE.0 {
                    assert!(
                        !fixed,
                        "DCM2_pattern_node::rigid_value (0x7a06f0) of a linear pattern of two fixed lines in \
                         DCM2_prune_part_pins (0x84edf0) comes with task B.4"
                    );
                    false
                } else {
                    kind & !2 == 0 && fixed
                };
                !stays && self.an_angular_geometry(gact) && self.prune_rigid_star_angle_component(star)
            }
            GeometryKind::CIRCULAR_PATTERN => {
                let reference = self.g_nodes[hub]
                    .pattern
                    .as_ref()
                    .expect("a circular pattern hub has its pattern data")
                    .reference;
                assert!(
                    self.geometry(gact).kind != GeometryKind::ELLIPSE || !self.concentric(gact, reference),
                    "prune_centre_component (slot 267) of an ellipse of a circular pattern in DCM2_prune_part_pins \
                     (0x84edf0) comes with task B.4"
                );
                false
            }
            _ => false,
        }
    }

    /// The guard of `DCM2_prune_cp_angle_parts(stack)` (0x7dc720). O(h·(n + b)) for h hubs.
    ///
    /// The function reads only the circular pattern hubs (the type 17) of the stack whose internal status
    /// (`DCM2_s_node::status`) is not 2. For each active bond of the type 42 of such a hub (`store_all_active`), it
    /// goes on only if the star has its angle component (slot 303) and its first end (slot 282) is an angular
    /// geometry. Then the two loops of the function can act: `rigid_value`, the parallel and perpendicular partners,
    /// `DCM2_rate_part`, and slot 268 of the first loop, and `prune_angle_con_and_pattern_loops` of the second loop.
    ///
    /// # Panics
    ///
    /// Where the function can act: task B.4. Measured in `p4_circular_pattern`, the first end of the one star is a
    /// point.
    fn guard_cp_angle_parts(&self, hubs: &[Id<GNode>]) {
        for &hub in hubs.iter().rev() {
            if self.geometry(hub).kind != GeometryKind::CIRCULAR_PATTERN || self.s_status(hub) == STATUS_2 {
                continue;
            }
            let mut bonds = Vec::new();
            self.store_active_bonds_of_kind(hub, PATTERN_STAR_D, None, &mut bonds);
            for &h in bonds.iter().rev() {
                let d = self.bonds[h].d_node;
                if self.bonds[h].passive || !self.part_pin_component(d).active_angle() {
                    continue;
                }
                let gact = self.gact_node(self.part_pin_star(d));
                assert!(
                    !self.an_angular_geometry(gact),
                    "DCM2_prune_cp_angle_parts (0x7dc720) of a circular pattern of an angular geometry in \
                     DCM2_prune_part_pins (0x84edf0) comes with task B.4"
                );
            }
        }
    }

    /// The guard of `DCM2_prune_rt_angle_parts(stack)` (0x951b70). The result is `false`: the function prunes nothing
    /// where the guard does not stop. O(h·(n + b)) for h hubs.
    ///
    /// The function reads only the hubs of the stack (from the top) with a relative transform node (slot 152,
    /// `relative_transform_node`). Slot 152 of a pattern node is null. For such a hub, the active bonds of the type 65
    /// (`store_all_active`) whose star has the angle component (slot 303) go into two loops:
    ///
    /// 1. A bond whose first end (slot 282) is an angular geometry gets the partners of the set of that end along the
    ///    bond type 3 (`store_bonds_along` of the type 64), `DCM2_rate_part`, and slot 268 of each partner star that
    ///    is not the best.
    /// 2. A bond whose two ends (slots 282 and 283) are parallel or perpendicular ([`Self::same_parallel_class`] and
    ///    [`Self::perpendicular`]) puts its star onto a stack. With two stars or more, `prune_angle_component` of each
    ///    star that is not the best.
    ///
    /// Measured in `p4_relative_transform`: the two pins of the hub g8 have points as their ends, thus no loop acts.
    ///
    /// # Panics
    ///
    /// Where the two loops can act: task B.4.
    fn guard_rt_angle_parts(&self, hubs: &[Id<GNode>]) -> bool {
        for &hub in hubs.iter().rev() {
            if self.g_nodes[hub].relative_transform.is_none() {
                continue;
            }
            let mut bonds = Vec::new();
            self.store_active_bonds_of_kind(hub, ConstraintKind::EQUAL_RELATIVE_TRANSFORM_CEN, None, &mut bonds);
            let mut parallel_stars = 0_usize;
            for &h in bonds.iter().rev() {
                let d = self.bonds[h].d_node;
                if !self.part_pin_component(d).active_angle() {
                    continue;
                }
                let star = self.part_pin_star(d);
                let (gact, goth) = (self.gact_node(star), self.goth_node(star));
                assert!(
                    !self.an_angular_geometry(gact),
                    "the first loop of DCM2_prune_rt_angle_parts (0x951b70) with an angular end comes with task B.4"
                );
                if self.same_parallel_class(gact, goth) || self.perpendicular(gact, goth) {
                    parallel_stars += 1;
                }
            }
            assert!(
                parallel_stars < 2,
                "prune_angle_component of the {parallel_stars} stars of the second loop of DCM2_prune_rt_angle_parts \
                 (0x951b70) comes with task B.4"
            );
        }
        false
    }

    /// The centre test of 0x84edf0 for the hub `hub` (decompiled lines 216 to 438). O(b·(n + b)) for b bonds of the
    /// sets of the ends.
    ///
    /// 1. The active bonds of the types 42 and 65 of the hub (`store_all_active`, 0x5eaf30), from the last push.
    /// 2. A bond goes on if its star has the centre component (slot 304, `active_centre_component`) and its first end
    ///    A (slot 282) is a concentric geometry ([`a_concentric_geometry`]). Let B be the second end (slot 283) and
    ///    m the multiplier of A and B (slot 294).
    /// 3. The bonds of the types 64 and then 42 of the set of A along the bond type 1 (`store_bonds_along`, 0x5ed340)
    ///    give the candidates, from the last push: an active bond with the centre component whose hub has the
    ///    identity class of `hub` (more than 0), whose star partner P is concentric with B
    ///    ([`Self::concentric`]), whose d node does not have the internal status 2 if its hub is a relative transform
    ///    node, and whose multiplier of its end and P is equal to m (slot 367, [`Self::equal_multipliers`]).
    /// 4. With two candidates or more, `DCM2_rate_part` (0x8473f0) selects the best, and slot 267
    ///    (`prune_centre_component`) prunes the others.
    ///
    /// Measured: one candidate (the bond of the star itself) for each pin of a point star, also for the two
    /// relative transform pins of `p4_relative_transform`.
    ///
    /// # Panics
    ///
    /// For two candidates or more: task B.4.
    fn prune_part_centres(&self, hub: Id<GNode>) {
        let mut pins = Vec::new();
        self.store_active_of_two_kinds(
            hub,
            [PATTERN_STAR_D, ConstraintKind::EQUAL_RELATIVE_TRANSFORM_CEN],
            None,
            &mut pins,
        );
        for &h in pins.iter().rev() {
            let d = self.bonds[h].d_node;
            if self.bonds[h].passive || !self.part_pin_component(d).active_centre() {
                continue;
            }
            let star = self.part_pin_star(d);
            let (gact, goth) = (self.gact_node(star), self.goth_node(star));
            if !a_concentric_geometry(self.geometry(gact).kind) {
                continue;
            }
            let m = self.pin_multiplier(d, gact, goth);
            let mut along = self.store_bonds_along(gact, ALONG_1, ConstraintKind::EQUAL_RELATIVE_TRANSFORM_END);
            along.extend(self.store_bonds_along(gact, ALONG_1, PATTERN_STAR_D));
            let class = self.g_nodes[hub].identity_class;
            let candidates = along
                .iter()
                .rev()
                .filter(|&&b| {
                    let other = self.bonds[b].d_node;
                    if self.bonds[b].passive || !self.part_pin_component(other).active_centre() {
                        return false;
                    }
                    let other_hub = self
                        .pin_hub_of_d(other)
                        .unwrap_or_else(|| panic!("slot 289 of the pin {other:?} gives no hub"));
                    if class <= 0 || self.g_nodes[other_hub].identity_class != class {
                        return false;
                    }
                    let status = self.geometry(other_hub).kind != GeometryKind::RELATIVE_TRANSFORM
                        || self.d_status(other) != STATUS_2;
                    self.pin_partner(b).is_some_and(|partner| {
                        self.concentric(goth, partner)
                            && status
                            && self.equal_multipliers(hub, m, self.pin_multiplier(other, self.bonds[b].g_node, partner))
                    })
                })
                .count();
            assert!(
                candidates < 2,
                "DCM2_rate_part (0x8473f0) and prune_centre_component (slot 267) of the {candidates} candidates of \
                 DCM2_prune_part_pins (0x84edf0) come with task B.4"
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::a_concentric_geometry;
    use crate::model::arena::Id;
    use crate::model::kinds::GeometryKind;
    use crate::system::nodes::{DNode, FixedState, GNode};
    use crate::system::test_app::{Shape, TestApp};
    use crate::system::{Partition, System};

    /// A system with the line 1, a linear pattern of the line 1, and the star of a PATTERNED d node of the two
    /// geometries `a` and `b` with the multiplier 1. The PATTERNED count of the global data is 1. The result is the
    /// system, the star g node, and the partition.
    fn star(a: Shape, b: Shape) -> (System<TestApp>, Id<GNode>, Id<Partition>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        s.app.shapes.insert(2, a);
        s.app.shapes.insert(3, b);
        s.app.dimensions.insert(20, (DType::Patterned, 0.0));
        s.app.multipliers.insert(20, 1);
        let g: Vec<_> = (1..=3)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        let pattern = s.add_pattern(AppPtr::from_addr(10), g[0]).expect("a linear pattern");
        let d = s
            .add_d3(AppPtr::from_addr(20), g[1], g[2], pattern)
            .expect("a patterned dimension");
        s.prepare_patterned_for_resolve(d, true);
        let p = s.partition_of_d(d);
        s.partitions[p].global_data.patterned = 1;
        let star = s.d_nodes[d].star.expect("the star of the PATTERNED d node");
        (s, star, p)
    }

    /// The rows of the three star d nodes of `star`.
    fn rows(s: &System<TestApp>, star: Id<GNode>) -> [i32; 3] {
        s.star_d_nodes(star).map(|d: Id<DNode>| s.d_nodes[d].rows)
    }

    /// Two free parallel lines at the distance 1.5 along the direction of the pattern
    fn two_lines() -> (Shape, Shape) {
        (Shape::Line([0.0, 0.0], [0.0, 1.0]), Shape::Line([1.5, 0.0], [0.0, 1.0]))
    }

    #[test]
    fn the_star_of_two_free_lines_loses_its_angle_component() {
        let (a, b) = two_lines();
        let (mut s, star, p) = star(a, b);
        assert_eq!(rows(&s, star), [2, 2, 2]);
        assert!(s.prune_part_pins(p));
        assert_eq!(s.g_nodes[star].rigid_star.map(|r| r.component), Some(1));
        assert_eq!(rows(&s, star), [1, 1, 1]);
        assert!(!s.prune_part_pins(p), "the angle component is gone");
        assert_eq!(rows(&s, star), [1, 1, 1]);
    }

    #[test]
    fn the_star_of_two_points_keeps_its_components() {
        let (mut s, star, p) = star(Shape::Point([0.0, 0.0]), Shape::Point([1.0, 0.0]));
        assert!(!s.prune_part_pins(p));
        assert_eq!(s.g_nodes[star].rigid_star.map(|r| r.component), Some(3));
        assert_eq!(rows(&s, star), [2, 2, 2]);
    }

    #[test]
    fn no_count_gives_no_prune() {
        let (a, b) = two_lines();
        let (mut s, star, p) = star(a, b);
        s.partitions[p].global_data.patterned = 0;
        assert!(!s.prune_part_pins(p));
        assert_eq!(rows(&s, star), [2, 2, 2]);
    }

    #[test]
    #[should_panic(expected = "DCM2_pattern_node::rigid_value (0x7a06f0) of a linear pattern of two fixed lines")]
    fn two_fixed_lines_stop_at_the_rigid_value() {
        let (a, b) = two_lines();
        let (mut s, star, p) = star(a, b);
        for g in [s.gact_node(star), s.goth_node(star)] {
            s.g_nodes[g].fixed = FixedState::FIXED;
        }
        let _ = s.prune_part_pins(p);
    }

    #[test]
    fn the_concentric_geometries_are_the_points_the_circles_the_ellipses_and_the_circular_patterns() {
        let concentric: Vec<i32> = (-1..40).filter(|&t| a_concentric_geometry(GeometryKind(t))).collect();
        assert_eq!(concentric, [0, 2, 3, 12, 17]);
    }
}
