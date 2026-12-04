//! The add of a dimension on three or four geometries (task B.4): SYMMETRIC (9), MIDPOINT (14), and EQUAL_DISTANCE
//! (13).
//!
//! The manager functions `add_d` (0x68ea70 for three, 0x68ece0 for four geometries) merge the partitions of the
//! geometries with the general `merge` (0x6a6ed0). Then the partition functions `add_d` (0x642db0, 0x465250) ask
//! `dimension_type`, test the geometries with `DCM2_dm_allowed`, and make the d node. The d node has the usual two
//! bonds on g1 and g2. Each other geometry gets a `DCM2_hx_node` (0x61f070), which is not a bond: the port keeps
//! these geometries in [`DNode::extra`].
//!
//! The solve of these d nodes is not ported. The three types have their own d node vtables: a ported function of the
//! base class stops for them at each overridden slot (module `derived`).

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::dimension_edit::Facts;
use super::nodes::{DNode, GNode};
use super::{Partition, System};
use crate::measure::allowed::{allowed_four, allowed_three};
use crate::model::arena::Id;
use crate::model::dimension::DimensionData;
use crate::model::kinds::ConstraintKind;

impl<F: Application> System<F> {
    /// Add a constraint on three geometries: `DCM2_idim_sys_manager::add_d(ad, g1, g2, g3, false)` (0x68ea70) and
    /// the partition `add_d` (0x642db0). O(n) in the nodes of the merged partitions.
    ///
    /// The manager replaces the g nodes with `DCM2_part_replacement(g1, g2, g3, null)` (0x797290,
    /// `part_replacements`). It reads the partitions of g3, g2, and g1 (in this sequence, with no side effect),
    /// merges them, and adds the d node in the merged partition. The directed distance test after the add gives no
    /// merge, because these types have no directed record. Then the manager deletes the two checkers, also after a
    /// null result.
    pub fn add_d3(&mut self, ad: AppPtr, g1: Id<GNode>, g2: Id<GNode>, g3: Id<GNode>) -> Option<Id<DNode>> {
        let [g1, g2, g3] = self.part_replacements([g1, g2, g3]);
        let (p3, p2, p1) = (self.partition_of(g3), self.partition_of(g2), self.partition_of(g1));
        let target = self.merge_many(p1, p2, Some(p3), None);
        let d = self.add_d3_to_partition(target, ad, g1, g2, g3);
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        self.send_frustum_reads();
        d
    }

    /// Add a constraint on four geometries: `DCM2_idim_sys_manager::add_d(ad, g1, g2, g3, g4, false)` (0x68ece0) and
    /// the partition `add_d` (0x465250). O(n) in the nodes of the merged partitions.
    ///
    /// The manager replaces the g nodes with `DCM2_part_replacement(g1, g2, g3, g4)` (0x797290,
    /// `part_replacements`). It reads the partitions of g4, g3, g2, and g1, merges them, and adds the d node in
    /// the merged partition. Then it deletes the two checkers.
    pub fn add_d4(
        &mut self,
        ad: AppPtr,
        g1: Id<GNode>,
        g2: Id<GNode>,
        g3: Id<GNode>,
        g4: Id<GNode>,
    ) -> Option<Id<DNode>> {
        let [g1, g2, g3, g4] = self.part_replacements([g1, g2, g3, g4]);
        let (p4, p3) = (self.partition_of(g4), self.partition_of(g3));
        let (p2, p1) = (self.partition_of(g2), self.partition_of(g1));
        let target = self.merge_many(p1, p2, Some(p3), Some(p4));
        let d = self.add_d4_to_partition(target, ad, [g1, g2, g3, g4]);
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        self.send_frustum_reads();
        d
    }

    /// `DCM2_idim_sys_manager::merge(a, b, c, d, null)` (0x6a6ed0) with no output flag: the partition T of up to four
    /// partitions. O(n) in the nodes of the merged partitions.
    ///
    /// T is the main partition if it is one of the four (its place gets `a`), else `a`. Then each other partition
    /// that is not T and not a partition before it goes into T: `reset(false, false, true, false)` of T and of the
    /// other partition, `move_nodes`, and `safe_delete`. The first merge with the partition of `b` resets T with
    /// the clean up (`reset(false, true, true, false)`). After a merge, `undo_splits(T)`, and T goes on the
    /// repartition stack unless it is main. With no merge, the function returns T with no other step.
    pub(crate) fn merge_many(
        &mut self,
        a: Id<Partition>,
        b: Id<Partition>,
        c: Option<Id<Partition>>,
        d: Option<Id<Partition>>,
    ) -> Id<Partition> {
        if !self.partitioned {
            return a;
        }
        let main = self.main;
        let (mut t, mut b, mut c, mut d) = (main, b, c, d);
        if main != a {
            if main == b {
                b = a;
            } else if c == Some(main) {
                c = Some(a);
            } else if d == Some(main) {
                d = Some(a);
            } else {
                t = a;
            }
        }
        // The decompiled text tests C against B and T, and D against T, C, and B (v12, v26).
        let take_c = c.filter(|&c| c != b && c != t);
        let take_d = d.filter(|&d| d != t && Some(d) != c && d != b);
        let mut merged = false;
        if b != t {
            self.reset_with_clean_up(t);
            self.merge_into(t, b);
            merged = true;
        }
        if let Some(c) = take_c {
            self.reset(t, true);
            self.merge_into(t, c);
            merged = true;
        }
        if let Some(d) = take_d {
            self.reset(t, true);
            self.merge_into(t, d);
            merged = true;
        }
        if merged {
            self.undo_splits(t);
            self.set_requires_partitioning(t);
        }
        t
    }

    /// One merge step of [`Self::merge_many`]: `reset(false, false, true, false)` of `o`, `move_nodes(o, t)`, and
    /// `safe_delete(o)`. O(n) in the nodes of `o`.
    pub(crate) fn merge_into(&mut self, t: Id<Partition>, o: Id<Partition>) {
        self.reset_partition(o, true);
        self.move_nodes(o, t);
        self.safe_delete(o);
    }

    /// The partition `add_d` on three geometries (0x642db0). O(1) plus the reset and the cache refresh.
    ///
    /// Two equal geometries or a null `ad` give `None` with no callback. The equal-scalar node of g3 (slot 149) is
    /// null for a geometry of the slice. Then `dimension_type` and `DCM2_dm_allowed` (0x38ba40). The reset of the
    /// partition (`reset(true)`) comes before the d node. The d node gets `just_constructed` (slot 39, 0x412f50) and
    /// `update_cache(true)` (slot 50, 0x4080d0). SYMMETRIC also gets `set_root_number(1)` (slot 60, 0x401a30). At the
    /// end, g1 and g2 get the d node in their lists of application d nodes.
    ///
    /// Different from the add on two geometries (0x6506a0), this function does not call `activate` (slot 52) and does
    /// not clear the balance byte +2428. The two vtables of SYMMETRIC (0xdbb430) and MIDPOINT (0xdf3170) have the
    /// plain functions in the slots 39 and 50 (measured in the relocations).
    ///
    /// # Panics
    ///
    /// For the replay commands 8 and 9 (task K.4). The type 31 (ARC_LENGTH) gets its own constructor
    /// (`System::new_arc_length_d_node`) and its own slot 50 (`System::update_arc_length_cache`). The type 16 (PATTERNED)
    /// gets the data of `System::init_patterned_d_node` after its hx node. The type 26 (PATTERNED_2D) gives `None`
    /// after the reset if `DCM2_patt2d_g_node::allows_d_node` (0x7a9b50) is false, and else it gets the data of
    /// `System::init_patterned_2d_d_node` after its hx node. The type 30 (EQUAL_RELATIVE_TRANSFORM) gets the data of
    /// `System::init_equal_relative_transform_d_node` after its hx node.
    fn add_d3_to_partition(
        &mut self,
        p: Id<Partition>,
        ad: AppPtr,
        g1: Id<GNode>,
        g2: Id<GNode>,
        g3: Id<GNode>,
    ) -> Option<Id<DNode>> {
        if g1 == g2 || g1 == g3 || g2 == g3 || ad.is_null() {
            return None;
        }
        // Slot 149 of g3 (`external_equal_dist`): a size geometry gets an EQUAL constraint.
        if self.is_external_equal_dist(g3) {
            return self.add_equal_constraint_d(p, ad, g1, g2, g3);
        }
        let kind = ConstraintKind(self.app.dimension_type(ad) as i32);
        let facts = |g: Id<GNode>| Facts {
            geometry: self.geometry(g),
            node: g,
        };
        if !allowed_three(kind, &facts(g1), &facts(g2), &facts(g3)) {
            return None;
        }
        assert!(
            !matches!(self.partitions[p].last_command, 8 | 9),
            "the replay path of add_d with three geometries (0x642db0) comes with task K.4"
        );
        self.reset(p, true);
        assert!(
            matches!(kind.0, 9 | 14 | 16 | 26 | 30 | 31),
            "the d node of type {} on three geometries (0x642db0) comes with tasks B.3, B.4, and B.5",
            kind.0
        );
        if kind == ConstraintKind::PATTERNED_2D && !self.allows_pattern_2d_d_node(g3, g1, g2) {
            return None;
        }
        let d = if kind == ConstraintKind::ARC_LENGTH {
            self.new_arc_length_d_node(p, ad, g1, g2, g3)
        } else {
            let d = self.new_d_node(p, ad, g1, g2, kind);
            self.new_hx_node(d, g3, 0);
            d
        };
        if kind == ConstraintKind::PATTERNED {
            self.init_patterned_d_node(d, g3);
        }
        if kind == ConstraintKind::PATTERNED_2D {
            self.init_patterned_2d_d_node(d, g3);
        }
        if kind == ConstraintKind::EQUAL_RELATIVE_TRANSFORM {
            self.init_equal_relative_transform_d_node(d, g3);
        }
        self.just_constructed(d);
        self.update_d_cache(d, true);
        if kind == ConstraintKind::SYMMETRIC {
            self.set_symmetric_root_number(d, 1);
        }
        for g in [g1, g2] {
            self.add_application_d_node(g, d);
        }
        Some(d)
    }

    /// The partition `add_d` on four geometries (0x465250). O(n) in the application d nodes of the four geometries,
    /// plus the reset and the cache refresh.
    ///
    /// The reset of the partition (`reset(false, false, true, false)`) comes first, also for a null result. A null
    /// `ad`, g3 equal to g4, or g1 equal to g2 gives `None`. Then `dimension_type` and `DCM2_dm_allowed` (0x38bcb0).
    /// The constructor of the d node is `DCM2_equal_dimension_d_node(g1, g2, g3, g4, list, 13, ad, false)` (0x462720):
    /// the plain d node on g1 and g2, then the internal dimension data of g3 and g4 (+328, [`Self::new_dd_from_hps`],
    /// because the slice has no offset tree), then the hx nodes of g3 (+304) and g4 (+360). Then the plain
    /// `just_constructed` (0x412f50) and `update_cache(true)` (0x465220), which also refreshes the internal dimension
    /// data. At the end, g1, g2, g3, and g4 get the d node in their lists of application d nodes, in this sequence.
    ///
    /// The type is always 13: the constructor gets the constant 13, not the answer of `dimension_type`.
    fn add_d4_to_partition(&mut self, p: Id<Partition>, ad: AppPtr, g: [Id<GNode>; 4]) -> Option<Id<DNode>> {
        self.reset(p, true);
        let [g1, g2, g3, g4] = g;
        if ad.is_null() || g3 == g4 || g1 == g2 {
            return None;
        }
        let kind = ConstraintKind(self.app.dimension_type(ad) as i32);
        let facts = |g: Id<GNode>| Facts {
            geometry: self.geometry(g),
            node: g,
        };
        if !allowed_four(kind, &facts(g1), &facts(g2), &facts(g3), &facts(g4)) {
            return None;
        }
        let d = self.new_d_node(p, ad, g1, g2, ConstraintKind::EQUAL_DISTANCE);
        let internal = self.new_dd_from_hps(ad, ConstraintKind::EQUAL_DISTANCE, g3, g4);
        self.d_nodes[d].internal = Some(Box::new(internal));
        self.new_hx_node(d, g3, 0);
        self.new_hx_node(d, g4, 1);
        self.just_constructed(d);
        self.update_d_cache(d, true);
        for g in g {
            self.add_application_d_node(g, d);
        }
        Some(d)
    }

    /// `DCM2_d_node::new_dd_from_hps(ad, null, t, G1, G2, false)` (0x405580) for two different geometries of a type
    /// that is not 17, 25, or `EQUAL_T`: the help points of `DCM2_encode_help_points` (0x383710), then the plain
    /// constructor `DCM2_dimension_data` (0x383d00). O(1).
    ///
    /// The callbacks are the ones of [`Self::encode_help_points`]: none for two geometries that are not curves.
    pub(super) fn new_dd_from_hps(
        &mut self,
        ad: AppPtr,
        kind: ConstraintKind,
        g1: Id<GNode>,
        g2: Id<GNode>,
    ) -> DimensionData {
        let code = self.encode_help_points(ad, kind, g1, g2);
        let kinds = (self.geometry(g1).kind, self.geometry(g2).kind);
        let mut data = DimensionData::new(kind, !ad.is_null(), 0.0, 0, None, Some(kinds));
        data.help_points = [code & 1 != 0, code & 2 != 0];
        data
    }

    /// `DCM2_dimension_data::update_cache(full)` (dd slot 12, 0x385740) of the internal dimension data (+328) of an
    /// EQUAL_DISTANCE d node, with g3 and g4 as G1 and G2. O(1).
    ///
    /// `set_dimension_properties` does not run on the internal data, thus it has no flag that reads an alignment or
    /// the rigidity. The type 13 has no curve distance flag and no value. Thus the refresh that is not full changes
    /// nothing, and the full refresh clears the directed record (0x385520), the dd alignment state (0x3856b0), and the
    /// half spaces (0x3850e0). The parents of g3 and g4 are different, thus the half spaces use the rules of the type
    /// 0. A permitted half space asks `equal_distance_half_space(ad, ag3, ag4, h1, h2)` through the wrapper
    /// `dimension_half_space` (0x560f50). Measured in `cb_equal_distance_half_space`: the second pair (point, line)
    /// gives the call with a null h1, after the call of the first pair.
    ///
    /// # Panics
    ///
    /// If the d node has no g3 or g4, for a help point (the refresh `update_hp_cache`, task G.7), and for a half space
    /// answer that is not 0 (refer to `equal_distance_half_spaces` of `dimension_edit`).
    pub(crate) fn update_internal_data_cache(&mut self, d: Id<DNode>, full: bool) {
        let [Some(g3), Some(g4)] = self.d_nodes[d].extra else {
            panic!("the internal dimension data of the d node {d:?} needs g3 and g4");
        };
        let help = self.d_nodes[d]
            .internal
            .as_ref()
            .map_or([false; 2], |data| data.help_points);
        assert!(
            help == [false, false],
            "the refresh of a help point (update_hp_cache) comes with task G.7"
        );
        if !full {
            return;
        }
        // The internal dimension data of the second pair has the type 13 (EQUAL_DISTANCE).
        let want = self.half_space_rule(13, g3, g4, help);
        let mut half_spaces = [0, 0];
        if want.0 || want.1 {
            let (ad, a3, a4) = (self.d_nodes[d].app, self.geometry(g3).app, self.geometry(g4).app);
            let (r1, r2) =
                super::dimension_edit::equal_distance_half_spaces(self.app.equal_distance_half_space(ad, a3, a4, want));
            half_spaces = [if want.0 { r1.0 } else { 0 }, if want.1 { r2.0 } else { 0 }];
        }
        if let Some(data) = self.d_nodes[d].internal.as_deref_mut() {
            data.directed = None;
            data.dd_alignment_state = 0;
            data.half_spaces = half_spaces;
        }
    }

    /// `DCM2_hx_node::DCM2_hx_node(global, d, g)` (0x61f070): the geometry `g` becomes the third (`slot` 0) or the
    /// fourth (`slot` 1) geometry of `d`. O(n) in the application d nodes of `g`.
    ///
    /// The constructor puts the hx node in the list +432 of `g`. Then, if `DCM2_d_node::system(false)` (0x3fe2b0) is
    /// false, `g` gets `d` in its list of application d nodes. A new d node is in the dimension list of its
    /// partition, thus `system` is false.
    pub(super) fn new_hx_node(&mut self, d: Id<DNode>, g: Id<GNode>, slot: usize) {
        self.d_nodes[d].extra[slot] = Some(g);
        self.add_application_d_node(g, d);
    }

    /// `DCM2_g_node::add_application_d_node(d)`: `g` gets `d` at the end of its list of application d nodes, if the
    /// list does not have it. O(n) in the list.
    pub(super) fn add_application_d_node(&mut self, g: Id<GNode>, d: Id<DNode>) {
        let list = &mut self.g_nodes[g].app_d_nodes;
        if !list.contains(&d) {
            list.push(d);
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::system::System;
    use crate::system::test_app::{Shape, TestApp};

    /// A system with the shapes of the points 1 and 2 and the line 3. `add_g` puts each node in the main partition.
    fn system() -> System<TestApp> {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Point([0.0, 1.0]));
        s.app.shapes.insert(2, Shape::Point([3.0, -1.0]));
        s.app.shapes.insert(3, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        s
    }

    #[test]
    fn a_midpoint_has_the_third_geometry_and_one_row() {
        let mut s = system();
        s.app.shapes.insert(3, Shape::Point([1.0, 1.0]));
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        s.app.dimensions.insert(10, (DType::Midpoint, 0.0));
        let d = s
            .add_d3(AppPtr::from_addr(10), g[0], g[1], g[2])
            .expect("a midpoint of two points");
        assert_eq!(s.d_nodes[d].extra, [Some(g[2]), None]);
        assert_eq!(s.partition_of_d(d), s.main);
        // The hx node adds the d node to g3 first, then the add gives it to g1 and g2.
        assert_eq!(s.g_nodes[g[2]].app_d_nodes, vec![d]);
        assert_eq!(s.g_nodes[g[0]].app_d_nodes, vec![d]);
        assert_eq!(s.d_nodes[d].rows, 1);
    }

    #[test]
    fn the_pre_process_makes_the_star_of_an_active_midpoint() {
        let mut s = system();
        s.app.shapes.insert(3, Shape::Point([1.0, 1.0]));
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        s.app.dimensions.insert(10, (DType::Midpoint, 0.0));
        let d = s.add_d3(AppPtr::from_addr(10), g[0], g[1], g[2]).expect("a midpoint");
        let main = s.main;
        s.pre_process_constraints(main);
        assert!(s.d_nodes[d].star.is_some(), "slot 89 made the star");
        assert!(s.bonds[s.d_nodes[d].bonds[0]].passive, "the midpoint is passive");
        assert_eq!(s.partitions[main].global_data.midstar_centres, 1);
    }

    #[test]
    fn the_groups_of_partition_join_the_third_point_of_a_midpoint() {
        for third_first in [true, false] {
            let mut s = system();
            s.app.shapes.insert(3, Shape::Point([1.0, 1.0]));
            let order: [usize; 3] = if third_first { [3, 1, 2] } else { [1, 2, 3] };
            let mut g = [None; 3];
            for a in order {
                g[a - 1] = s.add_g(AppPtr::from_addr(a));
            }
            let g = g.map(|x| x.expect("a g node"));
            s.app.dimensions.insert(10, (DType::Midpoint, 0.0));
            let _ = s.add_d3(AppPtr::from_addr(10), g[0], g[1], g[2]);
            assert!(s.partition());
            let p = s.partition_of(g[0]);
            assert!(p != s.main, "the free group gets its own partition");
            assert!(
                g.iter().all(|&x| s.partition_of(x) == p),
                "the hx node joins g3 to the group (third first: {third_first})"
            );
        }
    }

    #[test]
    #[should_panic(expected = "the midpoint block of partition() (0x6ac5a0) with two fixed points")]
    fn a_midpoint_of_two_fixed_points_with_a_fixed_line_stops_in_partition() {
        let mut s = system();
        s.app.shapes.insert(4, Shape::Point([1.0, 1.0]));
        let g: Vec<_> = (1..=4).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        s.app.dimensions.insert(10, (DType::Midpoint, 0.0));
        let _ = s.add_d3(AppPtr::from_addr(10), g[0], g[1], g[3]);
        for &x in &g[..3] {
            s.fix(x);
        }
        s.partition();
    }

    #[test]
    fn the_merge_keeps_main_as_the_third_or_the_fourth_partition() {
        let mut s = system();
        let main = s.main;
        let (a, b) = (s.new_partition(), s.new_partition());
        assert_eq!(s.merge_many(a, b, Some(main), None), main);
        assert!(!s.partitions.contains(a) && !s.partitions.contains(b));
        let (a, b, c) = (s.new_partition(), s.new_partition(), s.new_partition());
        assert_eq!(s.merge_many(a, b, Some(c), Some(main)), main);
        assert!(![a, b, c].into_iter().any(|p| s.partitions.contains(p)));
        assert!(s.repartition.is_empty(), "main does not go on the repartition stack");
    }

    #[test]
    fn the_merge_of_one_partition_two_times_does_nothing() {
        let mut s = system();
        let a = s.new_partition();
        assert_eq!(s.merge_many(a, a, Some(a), None), a);
        assert!(s.partitions.contains(a));
        assert!(s.repartition.is_empty(), "no merge, thus no push");
    }

    #[test]
    fn equal_geometries_of_an_equal_distance_give_no_d_node() {
        let mut s = system();
        s.app.shapes.insert(3, Shape::Point([1.0, 1.0]));
        s.app.shapes.insert(4, Shape::Point([2.0, 1.0]));
        let g: Vec<_> = (1..=4).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        s.app.dimensions.insert(10, (DType::EqualDistance, 0.0));
        assert_eq!(s.add_d4(AppPtr::from_addr(10), g[0], g[1], g[2], g[2]), None);
        assert_eq!(s.add_d4(AppPtr::from_addr(10), g[0], g[1], g[1], g[0]), None);
    }

    #[test]
    fn an_equal_distance_has_its_internal_dimension_data_and_two_hx_nodes() {
        let mut s = system();
        s.app.shapes.insert(3, Shape::Point([1.0, 1.0]));
        s.app.shapes.insert(4, Shape::Point([2.0, 1.0]));
        let g: Vec<_> = (1..=4).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        s.app.dimensions.insert(10, (DType::EqualDistance, 0.0));
        let d = s
            .add_d4(AppPtr::from_addr(10), g[0], g[1], g[2], g[3])
            .expect("an equal distance of four points");
        let node = &s.d_nodes[d];
        assert_eq!(node.extra, [Some(g[2]), Some(g[3])]);
        let internal = node.internal.as_deref().expect("the internal dimension data +328");
        assert_eq!(internal.kind.0, 13);
        assert!(!internal.has_value(), "the type 13 has no value");
        assert_eq!(internal.half_spaces, [0, 0]);
        assert_eq!(node.rows, 1);
        for &x in &g {
            assert_eq!(s.g_nodes[x].app_d_nodes, vec![d]);
        }
    }

    #[test]
    fn an_equal_distance_with_a_shared_point_gives_the_d_node_once_to_the_point() {
        let mut s = system();
        s.app.shapes.insert(3, Shape::Point([1.0, 1.0]));
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        s.app.dimensions.insert(10, (DType::EqualDistance, 0.0));
        let d = s
            .add_d4(AppPtr::from_addr(10), g[0], g[1], g[0], g[2])
            .expect("the pairs (1, 2) and (1, 3)");
        assert_eq!(s.d_nodes[d].extra, [Some(g[0]), Some(g[2])]);
        assert_eq!(s.g_nodes[g[0]].app_d_nodes, vec![d]);
    }

    #[test]
    fn an_equal_distance_with_a_line_asks_the_half_space_of_the_line() {
        let mut s = system();
        s.app.shapes.insert(4, Shape::Point([2.0, 1.0]));
        let g: Vec<_> = (1..=4).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        s.app.dimensions.insert(10, (DType::EqualDistance, 0.0));
        s.app.take_log();
        let d = s.add_d4(AppPtr::from_addr(10), g[0], g[1], g[2], g[3]).unwrap();
        // The pair (point 1, point 2) permits no half space. The pair (line 3, point 4) permits the half space of the
        // line, thus the internal dimension data asks for it.
        let asked: Vec<String> = s
            .app
            .take_log()
            .into_iter()
            .filter(|line| line.contains("half_space"))
            .collect();
        assert_eq!(asked, ["equal_distance_half_space(10, 3, 4, (true, false))"]);
        assert_eq!(s.d_nodes[d].internal.as_ref().unwrap().half_spaces, [0, 0]);
    }

    #[test]
    #[should_panic(expected = "DCM2_process_equal_distance_half_spaces (0x465020)")]
    fn a_half_space_answer_of_an_equal_distance_stops() {
        let mut s = system();
        s.app.shapes.insert(4, Shape::Point([2.0, 1.0]));
        s.app.half_space_answer = Some(1);
        let g: Vec<_> = (1..=4).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        s.app.dimensions.insert(10, (DType::EqualDistance, 0.0));
        let _ = s.add_d4(AppPtr::from_addr(10), g[0], g[1], g[2], g[3]);
    }

    #[test]
    fn two_equal_geometries_give_no_d_node() {
        let mut s = system();
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        s.app.dimensions.insert(10, (DType::Symmetric, 0.0));
        assert_eq!(s.add_d3(AppPtr::from_addr(10), g[0], g[0], g[2]), None);
    }
}
