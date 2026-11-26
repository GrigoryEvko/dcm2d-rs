//! The add of a dimension on three or four geometries (task B.4): SYMMETRIC (9), MIDPOINT (14), and EQUAL_DISTANCE
//! (13).
//!
//! The manager functions `add_d` (0x68ea70 for three, 0x68ece0 for four geometries) merge the partitions of the
//! geometries with the general `merge` (0x6a6ed0). Then the partition functions `add_d` (0x642db0, 0x465250) ask
//! `dimension_type`, test the geometries with `DCM2_dm_allowed`, and make the d node. The d node has the usual two
//! bonds on g1 and g2. Each other geometry gets a `DCM2_hx_node` (0x61f070), which is not a bond: the port keeps
//! these geometries in [`DNode::extra`].
//!
//! The solve of these d nodes is not ported. `stop_at_multi_geometry_d_nodes` gives a named panic at the first stage
//! that reads them.

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::dimension_edit::Facts;
use super::nodes::{DNode, GNode};
use super::{Partition, System};
use crate::measure::allowed::{allowed_four, allowed_three};
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::list::nodes_of;

impl<F: Application> System<F> {
    /// Add a constraint on three geometries: `DCM2_idim_sys_manager::add_d(ad, g1, g2, g3, false)` (0x68ea70) and
    /// the partition `add_d` (0x642db0). O(n) in the nodes of the merged partitions.
    ///
    /// The manager reads the partitions of g3, g2, and g1 (in this sequence, with no side effect), merges them, and
    /// adds the d node in the merged partition. The directed distance test after the add gives no merge, because
    /// these types have no directed record. Then the manager deletes the two checkers, also after a null result.
    pub fn add_d3(&mut self, ad: AppPtr, g1: Id<GNode>, g2: Id<GNode>, g3: Id<GNode>) -> Option<Id<DNode>> {
        let (p3, p2, p1) = (self.partition_of(g3), self.partition_of(g2), self.partition_of(g1));
        let target = self.merge_many(p1, p2, Some(p3), None);
        let d = self.add_d3_to_partition(target, ad, g1, g2, g3);
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        d
    }

    /// Add a constraint on four geometries: `DCM2_idim_sys_manager::add_d(ad, g1, g2, g3, g4, false)` (0x68ece0) and
    /// the partition `add_d` (0x465250). O(n) in the nodes of the merged partitions.
    ///
    /// The manager reads the partitions of g4, g3, g2, and g1, merges them, and adds the d node in the merged
    /// partition. Then it deletes the two checkers.
    pub fn add_d4(
        &mut self,
        ad: AppPtr,
        g1: Id<GNode>,
        g2: Id<GNode>,
        g3: Id<GNode>,
        g4: Id<GNode>,
    ) -> Option<Id<DNode>> {
        let (p4, p3) = (self.partition_of(g4), self.partition_of(g3));
        let (p2, p1) = (self.partition_of(g2), self.partition_of(g1));
        let target = self.merge_many(p1, p2, Some(p3), Some(p4));
        let d = self.add_d4_to_partition(target, ad, [g1, g2, g3, g4]);
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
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
    fn merge_many(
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
    fn merge_into(&mut self, t: Id<Partition>, o: Id<Partition>) {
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
    /// For the replay commands 8 and 9 (task K.4), for the types 16, 26, 30, and 31 (tasks B.5 and B.3), and for
    /// the root number of SYMMETRIC (task B.4).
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
            matches!(kind.0, 9 | 14),
            "the d node of type {} on three geometries (0x642db0) comes with tasks B.3 and B.5",
            kind.0
        );
        let d = self.new_d_node(p, ad, g1, g2, kind);
        self.new_hx_node(d, g3, 0);
        self.just_constructed(d);
        self.update_d_cache(d, true);
        assert!(
            kind.0 != 9,
            "DCM2_symmetric_d_node::set_root_number (0x401a30) comes with task B.4"
        );
        for g in [g1, g2] {
            self.add_application_d_node(g, d);
        }
        Some(d)
    }

    /// The partition `add_d` on four geometries (0x465250). O(1) plus the reset and the cache refresh.
    ///
    /// The reset of the partition (`reset(false, false, true, false)`) comes first, also for a null result. A null
    /// `ad`, g3 equal to g4, or g1 equal to g2 gives `None`. Then `dimension_type` and `DCM2_dm_allowed` (0x38bcb0).
    /// The constructor of the d node is `DCM2_equal_dimension_d_node(g1, g2, g3, g4, list, 13, ad, false)` (0x462720):
    /// the plain d node on g1 and g2, then the internal dimension data of g3 and g4 (+328, `new_dd_from_hps` unless
    /// the two share an offset tree), then the hx nodes of g3 (+304) and g4 (+360). Then `just_constructed` and
    /// `update_cache(true)` (0x465220), which also refreshes the internal dimension data.
    ///
    /// # Panics
    ///
    /// At the internal dimension data of the constructor (0x462720, `new_dd_from_hps`): task B.4.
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
        let _plain = self.new_d_node(p, ad, g1, g2, ConstraintKind::EQUAL_DISTANCE);
        panic!(
            "the internal dimension data of EQUAL_DISTANCE (new_dd_from_hps in 0x462720) comes with task B.4, for \
             the geometries {g3:?} and {g4:?}"
        )
    }

    /// `DCM2_hx_node::DCM2_hx_node(global, d, g)` (0x61f070): the geometry `g` becomes the third (`slot` 0) or the
    /// fourth (`slot` 1) geometry of `d`. O(n) in the application d nodes of `g`.
    ///
    /// The constructor puts the hx node in the list +432 of `g`. Then, if `DCM2_d_node::system(false)` (0x3fe2b0) is
    /// false, `g` gets `d` in its list of application d nodes. A new d node is in the dimension list of its
    /// partition, thus `system` is false.
    fn new_hx_node(&mut self, d: Id<DNode>, g: Id<GNode>, slot: usize) {
        self.d_nodes[d].extra[slot] = Some(g);
        self.add_application_d_node(g, d);
    }

    /// `DCM2_g_node::add_application_d_node(d)`: `g` gets `d` at the end of its list of application d nodes, if the
    /// list does not have it. O(n) in the list.
    fn add_application_d_node(&mut self, g: Id<GNode>, d: Id<DNode>) {
        let list = &mut self.g_nodes[g].app_d_nodes;
        if !list.contains(&d) {
            list.push(d);
        }
    }

    /// The stop of a stage that reads the d nodes of a partition, if one of them has three or four geometries: the
    /// stages of the solve of SYMMETRIC, MIDPOINT, and EQUAL_DISTANCE come with task B.4. O(d) in the d nodes.
    ///
    /// # Panics
    ///
    /// If a d node of the partition `p` has a third geometry. The message gives the stage and its address.
    pub(crate) fn stop_at_multi_geometry_d_nodes(&self, p: Id<Partition>, stage: &str, address: u32) {
        let list = self.partitions[p].dimensions;
        if let Some(d) = nodes_of(&self.d_nodes, &self.d_lists, list)
            .into_iter()
            .find(|&d| self.d_nodes[d].extra[0].is_some())
        {
            panic!(
                "{stage} ({address:#x}) of a d node of type {} with three or four geometries comes with task B.4",
                self.d_nodes[d].kind.0
            );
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
    #[should_panic(expected = "pre_process_constraints (0x644050) of a d node of type 14")]
    fn the_stop_names_the_stage_of_a_midpoint() {
        let mut s = system();
        s.app.shapes.insert(3, Shape::Point([1.0, 1.0]));
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        s.app.dimensions.insert(10, (DType::Midpoint, 0.0));
        let _ = s.add_d3(AppPtr::from_addr(10), g[0], g[1], g[2]);
        s.stop_at_multi_geometry_d_nodes(s.main, "pre_process_constraints", 0x64_4050);
    }

    #[test]
    fn the_stop_does_nothing_with_no_third_geometry() {
        let s = system();
        s.stop_at_multi_geometry_d_nodes(s.main, "pre_process_constraints", 0x64_4050);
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
    #[should_panic(expected = "new_dd_from_hps in 0x462720")]
    fn an_equal_distance_stops_at_its_internal_dimension_data() {
        let mut s = system();
        s.app.shapes.insert(3, Shape::Point([1.0, 1.0]));
        s.app.shapes.insert(4, Shape::Point([2.0, 1.0]));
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

    #[test]
    #[should_panic(expected = "set_root_number (0x401a30)")]
    fn a_symmetric_d_node_stops_at_its_root_number() {
        let mut s = system();
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        s.app.dimensions.insert(10, (DType::Symmetric, 0.0));
        let _ = s.add_d3(AppPtr::from_addr(10), g[0], g[1], g[2]);
    }
}
