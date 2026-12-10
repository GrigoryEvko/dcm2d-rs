//! The tests of `partition()` and `merge` with the measured runs of the notes (section 120.6).

use super::*;
use crate::model::kinds::ConstraintKind;
use crate::system::refresh::ManagerCall;
use crate::system::test_app::{Shape, TestApp};
use dcm_types::AppPtr;
use dcm_types::enums::DType;

/// A system with the points `1..=count` at (a, 0), and with the distances `(pointer, a, b)`.
fn points(count: usize, distances: &[(usize, usize, usize)]) -> (System<TestApp>, Vec<Id<GNode>>) {
    let mut app = TestApp::default();
    for a in 1..=count {
        app.shapes.insert(a, Shape::Point([a as f64, 0.0]));
    }
    for &(d, ..) in distances {
        app.dimensions.insert(d, (DType::Distance, 1.0));
    }
    let mut s = System::new(app, 1.0e-8, 1000.0);
    let ids: Vec<_> = (1..=count)
        .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a point"))
        .collect();
    for &(d, a, b) in distances {
        s.add_d(AppPtr::from_addr(d), ids[a - 1], ids[b - 1])
            .expect("a distance");
    }
    s.app.take_log();
    (s, ids)
}

/// The application pointers of the unknown list of a partition, from the head.
fn unknown(s: &System<TestApp>, p: Id<Partition>) -> Vec<usize> {
    nodes_of(&s.g_nodes, &s.g_lists, s.partitions[p].unknown)
        .into_iter()
        .map(|g| s.geometry(g).app.addr())
        .collect()
}

/// The application pointers of the d node list of a partition, from the head.
fn dimensions(s: &System<TestApp>, p: Id<Partition>) -> Vec<usize> {
    nodes_of(&s.d_nodes, &s.d_lists, s.partitions[p].dimensions)
        .into_iter()
        .map(|d| s.d_nodes[d].app.addr())
        .collect()
}

/// The unknown lists of the partitions of the manager list, without main.
fn layout(s: &System<TestApp>) -> Vec<Vec<usize>> {
    let (last, rest) = s.partition_list.split_last().expect("main is in the list");
    assert_eq!(*last, s.main, "main is the tail of the manager list");
    rest.iter().map(|&p| unknown(s, p)).collect()
}

#[test]
fn an_abort_after_the_fixed_order_makes_no_partition() {
    let (mut s, ids) = points(2, &[(3, 1, 2)]);
    s.fix(ids[0]);
    s.globals.options.set_key(crate::options::keys::CALL_ABORT, 1, || false);
    s.app.abort_answer = true;
    s.app.take_log();
    assert!(s.partition());
    assert_eq!(s.app.take_log(), ["abort_dcm(0)"]);
    // Main has the fixed point first, but no group got a number.
    assert_eq!(s.partition_list, [s.main]);
    assert_eq!(unknown(&s, s.main), [1, 2]);
}

#[test]
fn the_last_push_of_the_repartition_stack_comes_first_in_main() {
    for first_push_is_p1 in [true, false] {
        let (mut s, _) = points(4, &[(101, 1, 2), (102, 3, 4)]);
        s.partition();
        let (p1, p2) = (s.partition_list[0], s.partition_list[1]);
        let pushes = if first_push_is_p1 { [p1, p2] } else { [p2, p1] };
        for p in pushes {
            s.set_requires_partitioning(p);
        }
        s.partition();
        let expected = if first_push_is_p1 {
            [vec![2, 1], vec![4, 3]]
        } else {
            [vec![4, 3], vec![2, 1]]
        };
        assert_eq!(layout(&s), expected);
    }
}

#[test]
fn a_merge_removes_the_deleted_partition_from_the_repartition_stack() {
    let (mut s, ids) = points(4, &[(101, 1, 2), (102, 3, 4)]);
    s.app.dimensions.insert(103, (DType::Distance, 4.0));
    s.partition();
    let (p1, p2) = (s.partition_list[0], s.partition_list[1]);
    s.set_requires_partitioning(p1);
    s.add_d(AppPtr::from_addr(103), ids[1], ids[2]).expect("a distance");
    assert_eq!(s.repartition, [p2]);
}

#[test]
fn the_number_rule_gives_the_limit_from_the_eleventh_partition() {
    // C = 1: the limit is 1 up to k = 9, thus each group opens a number.
    assert_eq!(next_number(0, 1, 2, 1, 50), (1, 2));
    assert_eq!(next_number(9, 1, 1, 1, 50), (10, 1));
    // k = 10: the limit is 50, thus the groups go together up to 50 g nodes.
    assert_eq!(next_number(10, 49, 1, 1, 50), (10, 50));
    assert_eq!(next_number(10, 49, 2, 1, 50), (11, 2));
    // The pitfall of the notes: C = 11 gives the start value 1, but the limit 50 already at k = 0.
    assert_eq!(next_number(0, 1, 3, 11, 50), (0, 4));
}

#[test]
fn two_points_put_the_fixed_point_first_and_read_it_first() {
    let (mut s, ids) = points(2, &[(3, 1, 2)]);
    s.fix(ids[0]);
    s.app.take_log();
    assert!(s.partition());
    assert_eq!(layout(&s), [vec![1, 2]]);
    let p1 = s.partition_list[0];
    assert_eq!(dimensions(&s, p1), [3]);
    assert!(s.is_empty_partition(s.main));
    // Each node has the number 0 and no walk flag again, and its partition is P1.
    for &g in &ids {
        assert_eq!((s.g_nodes[g].number, s.g_nodes[g].walk), (0, false));
        assert_eq!(s.partition_of(g), p1);
    }
    let d = nodes_of(&s.d_nodes, &s.d_lists, s.partitions[p1].dimensions)[0];
    assert_eq!(s.partition_of_d(d), p1);
    // The refresh of the first re_evaluate (notes 120.1): point 1, then point 2, then the distance.
    s.refresh_partition(p1, ManagerCall::RE_EVALUATE, 15);
    assert_eq!(
        s.app.take_log(),
        [
            "point_point(1)",
            "point_point(2)",
            "directed_distance(3)",
            "dimension_rigid(3)",
            "dimension_value(3)"
        ]
    );
    // A second call with no edit changes nothing.
    assert!(!s.partition());
    assert_eq!(layout(&s), [vec![1, 2]]);
}

#[test]
fn the_components_and_the_free_points_give_one_partition_each() {
    // Run a: points 1 to 6, the distances 101 (1, 3) and 102 (4, 6), no fix.
    let (mut s, _) = points(6, &[(101, 1, 3), (102, 4, 6)]);
    s.partition();
    assert_eq!(layout(&s), [vec![6, 4], vec![5], vec![3, 1], vec![2]]);
    assert_eq!(dimensions(&s, s.partition_list[0]), [102]);
    assert_eq!(dimensions(&s, s.partition_list[2]), [101]);
}

#[test]
fn a_fixed_point_joins_the_groups_that_touch_it() {
    // Run b: points 1, 2, 3, the distances 101 (1, 2) and 102 (1, 3), and the fixed point 1.
    let (mut s, ids) = points(3, &[(101, 1, 2), (102, 1, 3)]);
    s.fix(ids[0]);
    s.partition();
    assert_eq!(layout(&s), [vec![1, 3, 2]]);
    assert_eq!(dimensions(&s, s.partition_list[0]), [102, 101]);
}

#[test]
fn fifteen_free_points_give_ten_partitions() {
    // Run g of 110.9: the seeds 15 to 7 get the numbers 1 to 9, and the seeds 6 to 1 all get number 10.
    let (mut s, _) = points(15, &[]);
    s.partition();
    let mut expected: Vec<Vec<usize>> = (7..=15).rev().map(|a| vec![a]).collect();
    expected.push((1..=6).rev().collect());
    assert_eq!(layout(&s), expected);
}

#[test]
fn a_new_node_opens_a_new_partition_and_keeps_the_plan_of_main_prev() {
    let (mut s, ids) = points(3, &[(101, 1, 2)]);
    // Only 1 and 2 are in main at the first call: remove 3 from main for this call.
    let main_unknown = s.partitions[s.main].unknown;
    let spare = s.g_lists.insert(NodeList::new());
    move_to_list(&mut s.g_nodes, &mut s.g_lists, ids[2], Some(spare), None);
    s.partition();
    let p1 = s.partition_list[0];
    s.partitions[p1].last_command = 1;
    move_to_list(&mut s.g_nodes, &mut s.g_lists, ids[2], Some(main_unknown), None);
    // Run d of 121.4: reuse = P1 with n = 2, and the seed 3 gets number 2. P1 is not reset.
    s.partition();
    assert_eq!(layout(&s), [vec![2, 1], vec![3]]);
    assert_eq!(s.partition_list[0], p1);
    assert_eq!(s.partitions[p1].last_command, 1);
}

#[test]
fn number_one_resets_main_prev_when_a_group_goes_into_it() {
    // Ten partitions and main: C = 11, thus the limit is 50 at k = 1.
    let (mut s, ids) = points(16, &[]);
    let spare = s.g_lists.insert(NodeList::new());
    move_to_list(&mut s.g_nodes, &mut s.g_lists, ids[15], Some(spare), None);
    s.partition();
    let p10 = s.partition_list[9];
    assert_eq!(unknown(&s, p10), [6, 5, 4, 3, 2, 1]);
    s.partitions[p10].last_command = 1;
    let main_unknown = s.partitions[s.main].unknown;
    move_to_list(&mut s.g_nodes, &mut s.g_lists, ids[15], Some(main_unknown), None);
    s.partition();
    assert_eq!(s.partition_list.len(), 11);
    assert_eq!(unknown(&s, p10), [6, 5, 4, 3, 2, 1, 16]);
    assert_eq!(s.partitions[p10].last_command, 0);
}

#[test]
fn add_d_between_two_partitions_merges_them_and_divides_them_again() {
    // Run c before the solve: [P1 {4, 3}, P2 {2, 1}, main], then the distance 103 (2, 3).
    let (mut s, ids) = points(4, &[(101, 1, 2), (102, 3, 4)]);
    s.app.dimensions.insert(103, (DType::Distance, 4.0));
    s.partition();
    let (p1, p2) = (s.partition_list[0], s.partition_list[1]);
    assert_eq!(layout(&s), [vec![4, 3], vec![2, 1]]);
    s.add_d(AppPtr::from_addr(103), ids[1], ids[2]).expect("a distance");
    // T = P2 (the partition of g1), and P1 goes.
    assert_eq!(s.partition_list, [p2, s.main]);
    assert_eq!(unknown(&s, p2), [2, 1, 4, 3]);
    assert_eq!(dimensions(&s, p2), [103, 101, 102]);
    assert_eq!(s.repartition, [p2]);
    assert!(!s.partitions.contains(p1));
    assert_eq!(s.partitions[p2].changed_status, 4);
    // The next partition() puts T back into main, and the seed 2 finds all four points.
    s.partition();
    assert!(s.repartition.is_empty());
    assert_eq!(layout(&s), [vec![2, 1, 4, 3]]);
    assert_eq!(dimensions(&s, s.partition_list[0]), [103, 101, 102]);
}

#[test]
fn the_release_of_a_fixed_node_divides_its_partition_again() {
    // Run d: points 1 to 4, the distances 101 (1, 2) and 102 (3, 4), and the fixed point 1.
    let (mut s, ids) = points(4, &[(101, 1, 2), (102, 3, 4)]);
    s.fix(ids[0]);
    s.partition();
    assert_eq!(layout(&s), [vec![4, 3], vec![1, 2]]);
    let p2 = s.partition_list[1];
    s.fix(ids[0]);
    assert_eq!(s.repartition, [p2]);
    s.partition();
    assert_eq!(layout(&s), [vec![4, 3], vec![1, 2]]);
    assert!(!s.partitions.contains(p2));
}

#[test]
fn a_null_dimension_also_merges() {
    let (mut s, ids) = points(2, &[]);
    s.partition();
    assert_eq!(layout(&s), [vec![2], vec![1]]);
    assert_eq!(s.add_d(AppPtr::NULL, ids[0], ids[1]), None);
    assert_eq!(layout(&s), [vec![1, 2]]);
    assert_eq!(s.repartition.len(), 1);
}

#[test]
fn a_fixed_line_stops_the_fill_but_stays_in_the_group() {
    // The model of O.4 angle lines with only the line 1 fixed. One group, and the line is not shared.
    let mut app = TestApp::default();
    app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
    app.shapes.insert(2, Shape::Line([1.0, 1.0], [0.8, 0.6]));
    app.shapes.insert(3, Shape::Point([1.0, 1.0]));
    app.shapes.insert(4, Shape::Point([0.0, 0.0]));
    for (d, t) in [(10, DType::Angle), (11, DType::Coincident), (12, DType::Distance)] {
        app.dimensions.insert(d, (t, 1.0));
    }
    app.dimensions.insert(13, (DType::Coincident, 0.0));
    app.dimensions.insert(14, (DType::Distance, 3.0));
    let mut s = System::new(app, 1.0e-8, 1000.0);
    let g: Vec<_> = (1..=4)
        .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
        .collect();
    for (d, a, b) in [(10, 1, 2), (11, 3, 2), (12, 3, 1), (13, 4, 1), (14, 4, 3)] {
        s.add_d(AppPtr::from_addr(d), g[a - 1], g[b - 1]).expect("a constraint");
    }
    s.fix(g[0]);
    assert!(s.is_split_node(g[0]));
    s.partition();
    assert_eq!(layout(&s), [vec![1, 4, 3, 2]]);
    assert_eq!(dimensions(&s, s.partition_list[0]), [14, 13, 12, 11, 10]);
}

#[test]
fn the_fixed_circles_come_first_then_the_lines_then_the_points() {
    // Main holds [5, 4, 3, 2, 1]: the free point 5 and the fixed line 4, point 3, line 2, and circle 1.
    let mut app = TestApp::default();
    app.shapes.insert(1, Shape::Circle([10.0, 10.0], 1.0));
    app.shapes.insert(2, Shape::Line([0.0, 0.0], [1.0, 0.0]));
    app.shapes.insert(3, Shape::Point([3.0, 7.0]));
    app.shapes.insert(4, Shape::Line([0.0, 0.0], [0.6, 0.8]));
    app.shapes.insert(5, Shape::Point([5.0, 5.0]));
    for d in 11..=14 {
        app.dimensions.insert(d, (DType::Distance, 1.0));
    }
    let mut s = System::new(app, 1.0e-8, 1000.0);
    let g: Vec<_> = (1..=5)
        .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
        .collect();
    // The free point 5 connects the four fixed geometries into one group.
    for (d, a) in [(11, 1), (12, 2), (13, 3), (14, 4)] {
        s.add_d(AppPtr::from_addr(d), g[4], g[a - 1]).expect("a distance");
    }
    for &f in &g[..4] {
        s.fix(f);
    }
    s.partition();
    assert_eq!(layout(&s), [vec![1, 4, 2, 3, 5]]);
}

#[test]
fn step_10_erases_the_parallel_of_two_fixed_lines() {
    // `add_angular_constraints` makes a parallel, and step 10 erases it before the fill: two partitions.
    let mut app = TestApp::default();
    app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
    app.shapes.insert(2, Shape::Line([0.0, 5.0], [1.0, 0.0]));
    let mut s = System::new(app, 1.0e-8, 1000.0);
    let g: Vec<_> = (1..=2)
        .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a line"))
        .collect();
    s.fix(g[0]);
    s.fix(g[1]);
    s.partition();
    assert_eq!(layout(&s), [vec![2], vec![1]]);
    assert_eq!(s.globals.node_counter, 1);
    assert_eq!(bond_counts(&s), [0, 0]);
}

#[test]
fn the_second_fixed_point_of_an_identity_class_comes_first() {
    // Interpretation (not measured): "gfil" of add_equivalents. Main [2, 1] becomes [1, 2], and the application
    // coincidence joins the two fixed points into one group.
    let (mut s, ids) = points(2, &[]);
    s.app.dimensions.insert(9, (DType::Coincident, 0.0));
    s.add_d(AppPtr::from_addr(9), ids[0], ids[1]).expect("a coincidence");
    s.fix(ids[0]);
    s.fix(ids[1]);
    s.partition();
    assert_eq!(layout(&s), [vec![1, 2]]);
}

#[test]
fn a_fixed_line_comes_before_a_fixed_point_on_it() {
    let mut app = TestApp::default();
    app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
    app.shapes.insert(2, Shape::Point([0.0, 0.0]));
    app.dimensions.insert(9, (DType::Coincident, 0.0));
    let mut s = System::new(app, 1.0e-8, 1000.0);
    let g: Vec<_> = (1..=2)
        .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
        .collect();
    s.add_d(AppPtr::from_addr(9), g[1], g[0]).expect("a coincidence");
    s.fix(g[0]);
    s.fix(g[1]);
    s.partition();
    // Main holds [2, 1]. The line 1 comes first, as in o4_angle_lines.
    assert_eq!(layout(&s), [vec![1, 2]]);
}

#[test]
fn two_unrelated_fixed_geometries_get_two_partitions() {
    // The rule of r5b_point_on_line (measured): each fixed node that no seed found gets its own number.
    let (mut s, ids) = points(2, &[]);
    s.fix(ids[0]);
    s.fix(ids[1]);
    s.partition();
    assert_eq!(layout(&s), [vec![2], vec![1]]);
    assert_eq!(s.globals.node_counter, 0);
}

#[test]
fn each_radius_goes_into_the_partition_of_its_circle() {
    // The model of k3b_radius_partitions. Measured: P1 reads 1, 4, 2, dv(13), dv(11), dv(12), and P2 reads 3, dv(10).
    let mut app = TestApp::default();
    app.shapes.insert(1, Shape::Point([0.0, 0.0]));
    app.shapes.insert(2, Shape::Point([3.0, 1.0]));
    app.shapes.insert(3, Shape::Circle([20.0, 5.0], 3.0));
    app.shapes.insert(4, Shape::Circle([6.0, -2.0], 1.0));
    app.dimensions.insert(10, (DType::Radius, 2.0));
    app.dimensions.insert(11, (DType::Distance, 4.0));
    app.dimensions.insert(12, (DType::Radius, 1.5));
    app.dimensions.insert(13, (DType::Distance, 2.0));
    let mut s = System::new(app, 1.0e-8, 1000.0);
    let g: Vec<_> = (1..=4)
        .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
        .collect();
    s.add_r(AppPtr::from_addr(10), g[2]).expect("a radius");
    s.add_d(AppPtr::from_addr(11), g[0], g[1]).expect("a distance");
    s.add_r(AppPtr::from_addr(12), g[3]).expect("a radius");
    s.add_d(AppPtr::from_addr(13), g[1], g[3]).expect("a distance");
    s.fix(g[0]);
    s.partition();
    assert_eq!(layout(&s), [vec![1, 4, 2], vec![3]]);
    let radii = |s: &System<TestApp>, p: Id<Partition>| -> Vec<usize> {
        s.partitions[p].radii.map_or_else(Vec::new, |list| {
            nodes_of(&s.r_nodes, &s.r_lists, list)
                .into_iter()
                .map(|r| s.r_nodes[r].app.addr())
                .collect()
        })
    };
    let (p1, p2) = (s.partition_list[0], s.partition_list[1]);
    assert_eq!((radii(&s, p1), radii(&s, p2)), (vec![12], vec![10]));
    assert!(radii(&s, s.main).is_empty());
    assert!(s.r_nodes.iter().all(|(_, r)| r.number == 0 && !r.walk));
    // A merge moves the radius list after the d node list.
    let t = s.merge(p2, p1);
    assert_eq!((unknown(&s, t), radii(&s, t)), (vec![3, 1, 4, 2], vec![10, 12]));
}

/// The model of `k3b_point_on_fixed_circle` or `k3b_point_at_fixed_centre`: the fixed circle 1, the fixed point 2 at
/// `point`, the free point 3 with a distance to 2, and the free point 4 with a distance to 1.
fn point_and_fixed_circle(point: [f64; 2], centre: [f64; 2]) -> System<TestApp> {
    let mut app = TestApp::default();
    app.shapes.insert(1, Shape::Circle(centre, 2.0));
    app.shapes.insert(2, Shape::Point(point));
    app.shapes.insert(3, Shape::Point([5.0, 1.0]));
    app.shapes.insert(4, Shape::Point([-6.0, 2.0]));
    app.dimensions.insert(10, (DType::Distance, 2.0));
    app.dimensions.insert(11, (DType::Distance, 3.0));
    let mut s = System::new(app, 1.0e-8, 1000.0);
    let g: Vec<_> = (1..=4)
        .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
        .collect();
    s.add_d(AppPtr::from_addr(10), g[1], g[2]).expect("a distance");
    s.add_d(AppPtr::from_addr(11), g[0], g[3]).expect("a distance");
    s.fix(g[0]);
    s.fix(g[1]);
    s
}

/// The counts at +20 of the bond lists of the g nodes, in the order of the application pointers 1, 2, …
fn bond_counts(s: &System<TestApp>) -> Vec<i32> {
    let mut nodes: Vec<_> = s.g_nodes.iter().collect();
    nodes.sort_by_key(|(_, g)| s.geometries[g.geometry].app.addr());
    nodes.into_iter().map(|(_, g)| g.bond_counts.0[1]).collect()
}

/// The checks after `partition()` of [`point_and_fixed_circle`]: one partition, and step 17 erased the between-fixed
/// d node. Its creation number (3) stays used, thus the next d node gets 4.
fn check_one_partition_after_the_erase(mut s: System<TestApp>) {
    // Measured (the scenario): one partition 1, 2, 4, 3 with dv(11), dv(10).
    assert_eq!(layout(&s), [vec![1, 2, 4, 3]]);
    assert_eq!(dimensions(&s, s.partition_list[0]), [11, 10]);
    // From the code (0x640850, 0x61e200): the erase gives the bond counters their values from before the call.
    assert!(s.d_lists[s.partitions[s.main].system_dimensions].is_empty());
    assert_eq!(bond_counts(&s), [1, 1, 1, 1]);
    assert_eq!(s.d_nodes.iter().count(), 2);
    assert_eq!(s.globals.node_counter, 3);
    s.app.dimensions.insert(12, (DType::Distance, 1.0));
    let ids: Vec<_> = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[s.partition_list[0]].unknown);
    let d = s.add_d(AppPtr::from_addr(12), ids[2], ids[3]).expect("a distance");
    assert_eq!(s.d_nodes[d].creation_number, 4);
}

#[test]
fn a_fixed_point_on_a_fixed_circle_joins_the_two_groups() {
    let mut s = point_and_fixed_circle([2.0, 0.0], [0.0, 0.0]);
    s.partition();
    check_one_partition_after_the_erase(s);
}

#[test]
fn a_fixed_point_at_the_centre_of_a_fixed_circle_joins_the_two_groups() {
    let mut s = point_and_fixed_circle([1.0, 1.0], [1.0, 1.0]);
    s.partition();
    check_one_partition_after_the_erase(s);
}

/// The between-fixed d nodes of the partition `p`: the type, the flag word, the property bits, and the passive state
/// of the two bonds.
fn system_dimensions(s: &System<TestApp>, p: Id<Partition>) -> Vec<(ConstraintKind, u32, i32, [bool; 2])> {
    nodes_of(&s.d_nodes, &s.d_lists, s.partitions[p].system_dimensions)
        .into_iter()
        .map(|d| {
            let n = &s.d_nodes[d];
            (n.kind, n.flags, n.properties, n.bonds.map(|h| s.bonds[h].passive))
        })
        .collect()
}

#[test]
fn prune_overconstrained_keeps_a_concentric_active_and_the_reset_erases_it() {
    let mut s = point_and_fixed_circle([1.0, 1.0], [1.0, 1.0]);
    s.partition();
    let p = s.partition_list[0];
    assert!(s.prune_overconstrained(p));
    // "d_fixed_eq" goes to +144 with its bonds active: bit 2 of `make_bond`, 0x100 of `initialise`, and the
    // property bit 1 (a CONCENTRIC) of `just_constructed`.
    assert_eq!(
        system_dimensions(&s, p),
        [(ConstraintKind::CONCENTRIC, 0x102, 2, [false, false])]
    );
    assert_eq!(bond_counts(&s), [2, 2, 1, 1]);
    // The circle 1 and the point 2 get one concentric class (+152), thus they go into one bucket. The test has no
    // `order_dcm`, thus the free points keep the order of `partition()`.
    let class = |s: &System<TestApp>, a: usize| {
        s.g_nodes
            .iter()
            .find(|(_, g)| s.geometries[g.geometry].app.addr() == a)
            .map(|(_, g)| g.classes[1])
    };
    assert_eq!(class(&s, 1), class(&s, 2));
    assert_ne!(class(&s, 1), class(&s, 3));
    assert_eq!(unknown(&s, p), [3, 4, 1, 2]);
    s.reset_with(p, false, true, false, false);
    assert!(system_dimensions(&s, p).is_empty());
    assert_eq!(bond_counts(&s), [1, 1, 1, 1]);
}

/// `prune_overconstrained` (0x644410) writes the result of its `prune_identity` (decompiled line 535, the store at
/// 0x64488f) into +2508: the next identity class after the classes of the unknown list and of the resolved list.
#[test]
fn prune_overconstrained_writes_the_identity_count() {
    let mut s = point_and_fixed_circle([1.0, 1.0], [1.0, 1.0]);
    s.partition();
    let p = s.partition_list[0];
    s.partitions[p].plan.identity_count = -7;
    assert!(s.prune_overconstrained(p));
    let last = s.g_nodes.iter().map(|(_, g)| g.identity_class).max();
    assert_eq!(last, Some(4));
    assert_eq!(s.partitions[p].plan.identity_count, 5);
}

#[test]
fn prune_overconstrained_tests_for_an_abort_166_times_and_an_abort_erases_the_between_fixed_d_nodes() {
    let mut s = point_and_fixed_circle([1.0, 1.0], [1.0, 1.0]);
    s.globals.options.set_key(crate::options::keys::CALL_ABORT, 1, || false);
    s.partition();
    let p = s.partition_list[0];
    s.app.take_log();
    // The partition has classes, thus the rules make all 164 tests of the slice (measured in the original).
    // `strip_zero_triangles` adds one test for each of the two distances of `dimension_list`. The partition has no
    // line, thus `find_all_diamonds` makes no test.
    assert!(s.prune_overconstrained(p));
    assert_eq!(s.app.take_log().len(), 164 + 2);
    s.reset_with(p, false, true, false, false);
    // The first test aborts: the destructor of "d_fixed_eq" erases the CONCENTRIC that `add_identicals` made.
    s.app.abort_answer = true;
    assert!(!s.prune_overconstrained(p));
    assert_eq!(s.app.take_log(), ["abort_dcm(0)"]);
    assert!(system_dimensions(&s, p).is_empty());
    assert_eq!(bond_counts(&s), [1, 1, 1, 1]);
}

#[test]
fn prune_overconstrained_makes_a_coincident_passive_and_counts_the_bonds() {
    let mut s = point_and_fixed_circle([2.0, 0.0], [0.0, 0.0]);
    s.partition();
    let p = s.partition_list[0];
    assert!(s.prune_overconstrained(p));
    assert_eq!(
        system_dimensions(&s, p),
        [(ConstraintKind::COINCIDENT, 2, 0, [true, true])]
    );
    let active = |s: &System<TestApp>| -> Vec<i32> {
        let mut nodes: Vec<_> = s.g_nodes.iter().collect();
        nodes.sort_by_key(|(_, g)| s.geometries[g.geometry].app.addr());
        nodes.into_iter().map(|(_, g)| g.bond_counts.0[0]).collect()
    };
    assert_eq!(active(&s), [1, 1, 1, 1]);
    assert_eq!(bond_counts(&s), [2, 2, 1, 1]);
    // `DCM2_h_node::erase` (0x61e200): a passive bond does not change the active count.
    s.reset_with(p, false, true, false, false);
    assert_eq!(active(&s), [1, 1, 1, 1]);
    assert_eq!(bond_counts(&s), [1, 1, 1, 1]);
}

#[test]
fn the_coincident_gate_of_byte_32_needs_a_bond_that_is_not_between_fixed() {
    let mut app = TestApp::default();
    app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
    app.shapes.insert(2, Shape::Point([3.0, 0.0]));
    let mut s = System::new(app, 1.0e-8, 1000.0);
    for a in 1..=2 {
        let g = s.add_g(AppPtr::from_addr(a)).expect("a geometry");
        s.fix(g);
    }
    let main = s.main;
    let list = s.temporary_d_list(main);
    let mut b = BetweenFixed {
        system: main,
        list,
        in_partition: false,
    };
    // Decompiled lines 132 to 147 and 261 to 277 of 0x261c70: no bond of the point and of the line.
    s.add_simple_constraints(b);
    assert!(s.d_lists[list].is_empty());
    b.in_partition = true;
    s.add_simple_constraints(b);
    assert_eq!(nodes_of(&s.d_nodes, &s.d_lists, list).len(), 1);
    // The next call erases the d node of the last call first.
    s.add_simple_constraints(b);
    assert_eq!(nodes_of(&s.d_nodes, &s.d_lists, list).len(), 1);
    s.erase_d_list(list);
    s.drop_d_list(list);
    assert_eq!(bond_counts(&s), [0, 0]);
}

#[test]
fn an_identical_of_a_fixed_point_gets_no_second_coincident() {
    let mut app = TestApp::default();
    app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
    app.shapes.insert(2, Shape::Point([3.0, 0.0]));
    app.shapes.insert(3, Shape::Point([3.0, 0.0]));
    app.dimensions.insert(10, (DType::Coincident, 0.0));
    let mut s = System::new(app, 1.0e-8, 1000.0);
    let g: Vec<_> = (1..=3)
        .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
        .collect();
    s.add_d(AppPtr::from_addr(10), g[1], g[2]).expect("a coincidence");
    for &x in &g {
        s.fix(x);
    }
    let main = s.main;
    let list = s.temporary_d_list(main);
    let b = BetweenFixed {
        system: main,
        list,
        in_partition: true,
    };
    // The flag of the points of 0x261c70 holds the two points after the first point: the second gets no test.
    s.add_simple_constraints(b);
    let made = nodes_of(&s.d_nodes, &s.d_lists, list);
    assert_eq!(made.len(), 1);
    assert_eq!(s.d_nodes[made[0]].kind, ConstraintKind::COINCIDENT);
    s.erase_d_list(list);
    s.drop_d_list(list);
}

/// The between-fixed d nodes that `add_simple_constraints` and `add_equivalents` (the byte +32 equal to 1) make for
/// the fixed geometries `shapes` (the pointers 1, 2, …): the type and the two pointers, from the head.
fn between_fixed_of(shapes: &[Shape]) -> Vec<(ConstraintKind, [usize; 2])> {
    let mut app = TestApp::default();
    for (i, &shape) in shapes.iter().enumerate() {
        app.shapes.insert(i + 1, shape);
    }
    let mut s = System::new(app, 1.0e-8, 1000.0);
    for a in 1..=shapes.len() {
        let g = s.add_g(AppPtr::from_addr(a)).expect("a geometry");
        s.fix(g);
    }
    let main = s.main;
    let list = s.temporary_d_list(main);
    let b = BetweenFixed {
        system: main,
        list,
        in_partition: true,
    };
    s.add_simple_constraints(b);
    s.add_equivalents(b);
    let made = nodes_of(&s.d_nodes, &s.d_lists, list)
        .into_iter()
        .map(|d| {
            let n = &s.d_nodes[d];
            (n.kind, n.bonds.map(|h| s.geometry(s.bonds[h].g_node).app.addr()))
        })
        .collect();
    s.erase_d_list(list);
    s.drop_d_list(list);
    made
}

#[test]
fn a_fixed_point_on_a_fixed_ellipse_is_coincident() {
    // DCM2_ellipse_coincident_to_point (0x445eb0): |p − c| = 3 is in the band of the radii, and the projection gives
    // the point (3, 0) of the ellipse. Out of the band (5 > 3 + L, or 1 < 2 − L), the result is `false`.
    use super::measures::ellipse_coincident_to_point;
    let mut app = TestApp::default();
    app.shapes.insert(1, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 3.0, 2.0));
    let mut s = System::new(app, 1.0e-8, 1000.0);
    let g = s.add_g(AppPtr::from_addr(1)).expect("an ellipse");
    let (e, globals) = (s.bond_geometry(g), s.bond_globals());
    let on = |x: f64, y: f64| ellipse_coincident_to_point(d3u::geom::Vec2::new(x, y), &e, 1.0e-8, &globals);
    assert!(on(3.0, 0.0));
    assert!(on(0.0, -2.0));
    assert!(!on(5.0, 0.0));
    assert!(!on(1.0, 0.0));
    assert!(!on(2.5, 0.0));
}

#[test]
fn a_fixed_point_at_the_centre_of_a_fixed_ellipse_gets_a_concentric() {
    // Out of the band of the radii: no projection and no coincident. The centre gives a CONCENTRIC (measured: the
    // generated CAD models of the seeds 12769 and 963 give r = 0 and a CONCENTRIC with the properties 2).
    let ellipse = Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 3.0, 2.0);
    assert!(between_fixed_of(&[Shape::Point([5.0, 0.0]), ellipse]).is_empty());
    assert_eq!(
        between_fixed_of(&[Shape::Point([0.0, 0.0]), ellipse]),
        [(ConstraintKind::CONCENTRIC, [1, 2])]
    );
}

#[test]
fn a_fixed_circle_far_from_a_fixed_ellipse_is_not_tangent() {
    // DCM2_geometries_tangent (0x5cd530): | |c − c2| − r2 | = 8 is more than L + a, thus no near point.
    let ellipse = Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 3.0, 2.0);
    assert!(between_fixed_of(&[ellipse, Shape::Circle([10.0, 0.0], 2.0)]).is_empty());
}

#[test]
fn with_t_nodes_a_fixed_line_on_a_fixed_ellipse_gets_no_tangent() {
    // The feat session of the seed 3005: the line y = 22 touches the ellipse with the centre (146, 21) and the minor
    // radius 1. Without t nodes, `DCM2_geometries_tangent` accepts the pair. With the byte +16, `add_tangents`
    // (0x261000) sends the pair to the type class path, which `partition()` (the byte +32) skips.
    // The free point 3 on the line gives the line a bond, thus the pair is not two nodes with only between-fixed
    // bonds.
    let tangents = |t_nodes: bool| {
        let mut app = TestApp::default();
        app.shapes
            .insert(1, Shape::Ellipse([146.0, 21.0], [1.0, 0.0], 2.0, 1.0));
        app.shapes.insert(2, Shape::Line([132.0, 22.0], [1.0, 0.0]));
        app.shapes.insert(3, Shape::Point([140.0, 22.0]));
        app.dimensions.insert(10, (DType::Coincident, 0.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        s.globals.backdoor.create_t_nodes = t_nodes;
        let g = [1, 2, 3].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"));
        s.add_d(AppPtr::from_addr(10), g[2], g[1]).expect("a coincident");
        s.fix(g[0]);
        s.fix(g[1]);
        let main = s.main;
        let list = s.temporary_d_list(main);
        let b = BetweenFixed {
            system: main,
            list,
            in_partition: true,
        };
        s.add_simple_constraints(b);
        let made: Vec<_> = nodes_of(&s.d_nodes, &s.d_lists, list)
            .into_iter()
            .filter(|&d| s.d_nodes[d].kind == ConstraintKind::TANGENT)
            .map(|d| s.d_nodes[d].bonds.map(|h| s.geometry(s.bonds[h].g_node).app.addr()))
            .collect();
        s.erase_d_list(list);
        s.drop_d_list(list);
        made
    };
    assert_eq!(tangents(false), [[1, 2]]);
    assert!(tangents(true).is_empty());
}

#[test]
fn add_symmetries_adds_nothing_without_the_byte_19() {
    let mut app = TestApp::default();
    app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
    app.shapes.insert(2, Shape::Point([3.0, 2.0]));
    let mut s = System::new(app, 1.0e-8, 1000.0);
    for a in 1..=2 {
        let g = s.add_g(AppPtr::from_addr(a)).expect("a geometry");
        s.fix(g);
    }
    let main = s.main;
    s.partitions[main].global_data.symmetric = 1;
    let list = s.temporary_d_list(main);
    let b = BetweenFixed {
        system: main,
        list,
        in_partition: false,
    };
    // 0x25b731: `add_symmetries` returns at once if the manager globals byte +19 is 0.
    s.add_simple_constraints(b);
    assert!(s.d_lists[list].is_empty());
    s.drop_d_list(list);
}

#[test]
fn bulk_d_reverses_the_source_before_the_target() {
    let mut s = point_and_fixed_circle([2.0, 0.0], [0.0, 0.0]);
    let main = s.main;
    let (a, b) = (s.temporary_d_list(main), s.temporary_d_list(main));
    let ds: Vec<_> = s.d_nodes.iter().map(|(d, _)| d).collect();
    for &d in &ds {
        move_to_list(&mut s.d_nodes, &mut s.d_lists, d, Some(a), None);
    }
    let source = nodes_of(&s.d_nodes, &s.d_lists, a);
    s.bulk_d(a, b);
    let target = nodes_of(&s.d_nodes, &s.d_lists, b);
    assert_eq!(target, source.into_iter().rev().collect::<Vec<_>>());
    s.make_passive_d_list(b);
    assert!(s.bonds.iter().all(|(_, h)| h.passive));
}

#[test]
fn the_between_fixed_d_nodes_have_the_order_of_the_calls() {
    // The abort of step 11 keeps the between-fixed d nodes. The fixed point 3 is at the intersection of the fixed
    // lines 1 and 2, and on the fixed circle 4. No pair is tangent. Each new d node goes to the head of the list.
    let mut app = TestApp::default();
    app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
    app.shapes.insert(2, Shape::Line([0.0, 0.0], [0.0, 1.0]));
    app.shapes.insert(3, Shape::Point([0.0, 0.0]));
    app.shapes.insert(4, Shape::Circle([3.0, 4.0], 5.0));
    let mut s = System::new(app, 1.0e-8, 1000.0);
    let g: Vec<_> = (1..=4)
        .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
        .collect();
    for &f in &g {
        s.fix(f);
    }
    s.globals.options.set_key(crate::options::keys::CALL_ABORT, 1, || false);
    s.app.abort_answer = true;
    s.partition();
    let between: Vec<_> = nodes_of(&s.d_nodes, &s.d_lists, s.partitions[s.main].system_dimensions)
        .into_iter()
        .map(|d| {
            let n = &s.d_nodes[d];
            let [a, b] = n.bonds.map(|h| s.geometry(s.bonds[h].g_node).app.addr());
            (n.kind, a, b, n.creation_number)
        })
        .collect();
    // "g_fixed" is [1, 2, 3, 4], the reverse of main [4, 3, 2, 1]. The two lines are perpendicular: the line 1
    // gets a perpendicular with the line 2 in add_equivalents.
    assert_eq!(
        between,
        [
            (ConstraintKind::PERPENDICULAR, 1, 2, 4),
            (ConstraintKind::COINCIDENT, 3, 4, 3),
            (ConstraintKind::COINCIDENT, 3, 2, 2),
            (ConstraintKind::COINCIDENT, 3, 1, 1),
        ]
    );
    assert_eq!(bond_counts(&s), [2, 2, 3, 1]);
    // The next call erases them first, makes them again, and erases them in step 17. The d nodes join the four
    // fixed geometries into one group. The perpendicular puts the lines after the circle.
    s.app.abort_answer = false;
    s.globals.abort_flag = false;
    s.partition();
    assert_eq!(layout(&s), [vec![4, 2, 1, 3]]);
    assert_eq!(bond_counts(&s), [0, 0, 0, 0]);
    assert_eq!(s.globals.node_counter, 8);
}

#[test]
fn a_fixed_line_with_a_between_fixed_bond_to_a_later_group_gets_a_part_child() {
    // The fixed point 2 is on the fixed line 1, and the fixed circle 3 is far away. The free points 7 and 6 make
    // the groups 1 and 2. The free point 5 reaches the line in group 3, and the free point 4 reaches the point 2 in
    // group 4. `add_equivalents_to_sets` writes 0 into each number at its end, thus the point 2 has the number 0 in
    // the test of group 3, and the child of the line goes to group 3. The fill of group 4 then goes through the
    // between-fixed bond to the line. Measured: the lists probe of `k3c_between_fixed_line`.
    let mut app = TestApp::default();
    app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
    app.shapes.insert(2, Shape::Point([3.0, 0.0]));
    app.shapes.insert(3, Shape::Circle([0.0, 10.0], 1.0));
    for a in 4..=7 {
        app.shapes.insert(a, Shape::Point([a as f64, 5.0]));
    }
    app.dimensions.insert(8, (DType::Distance, 1.0));
    app.dimensions.insert(9, (DType::Distance, 1.0));
    let mut s = System::new(app, 1.0e-8, 1000.0);
    let g: Vec<_> = (1..=7)
        .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
        .collect();
    s.add_d(AppPtr::from_addr(8), g[3], g[1]).expect("a distance");
    s.add_d(AppPtr::from_addr(9), g[4], g[0]).expect("a distance");
    for &f in &g[..3] {
        s.fix(f);
    }
    s.partition();
    assert_eq!(s.g_nodes[g[0]].part_children.len(), 1);
    // The child has the application pointer 1 of the line.
    assert_eq!(layout(&s), [vec![7], vec![6], vec![1, 5], vec![1, 2, 4], vec![3]]);
    // Each number is 0 again after `move_partitioned`.
    assert!(s.g_nodes.iter().all(|(_, node)| node.number == 0));
}

#[test]
fn two_identical_fixed_points_are_one_group_with_no_between_fixed_d_node() {
    // The IDENTICAL of add_identicals (creation number 1) goes at the erase of add_simple_constraints. Then the two
    // points have no identity bond, thus the two go to add_concentrics: the identity finder flags the second point,
    // and the first point gets no CONCENTRIC (measured in the generated COMSOL model of the seed 13707).
    let mut app = TestApp::default();
    app.shapes.insert(1, Shape::Point([1.0, 2.0]));
    app.shapes.insert(2, Shape::Point([1.0, 2.0]));
    let mut s = System::new(app, 1.0e-8, 1000.0);
    let g: Vec<_> = (1..=2)
        .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a point"))
        .collect();
    s.fix(g[0]);
    s.fix(g[1]);
    assert!(s.partition());
    assert_eq!(s.globals.node_counter, 1);
    assert_eq!(bond_counts(&s), [0, 0]);
}

/// The model of the scenario `k3b_shared_fixed_line`: the fixed line 1, the points 2 and 3, and the distances 10 (1, 2)
/// and 11 (1, 3).
fn shared_line() -> (System<TestApp>, Vec<Id<GNode>>) {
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
    s.add_d(AppPtr::from_addr(11), g[0], g[2]).expect("a distance");
    s.fix(g[0]);
    s.app.take_log();
    (s, g)
}

/// The application pointers of the d nodes of the bond list of a g node, from the head.
fn bonds(s: &System<TestApp>, g: Id<GNode>) -> Vec<usize> {
    nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[g].bonds)
        .into_iter()
        .map(|h| s.d_nodes[s.bonds[h].d_node].app.addr())
        .collect()
}

#[test]
fn a_fixed_line_that_two_groups_share_gets_a_part_child_for_the_first_group() {
    let (mut s, g) = shared_line();
    let line = g[0];
    let counter = s.globals.geometry_counter;
    s.partition();
    // The seed 3 reaches the line first: its group gets the child, and the seed 2 gets the line.
    assert_eq!(layout(&s), [vec![1, 3], vec![1, 2]]);
    let (p1, p2) = (s.partition_list[0], s.partition_list[1]);
    assert_eq!((dimensions(&s, p1), dimensions(&s, p2)), (vec![11], vec![10]));
    let child = s.g_lists[s.partitions[p1].unknown].head().expect("the part child");
    assert_eq!(s.g_nodes[child].part_parent, Some(line));
    assert_eq!(s.g_nodes[line].part_children, [child]);
    assert_eq!((s.part_parent(child), s.part_parent(line)), (line, line));
    assert_eq!((s.partition_of(child), s.partition_of(line)), (p1, p2));
    // The child is fixed, and it has the creation number of the line. The counter advanced by one. The child has no
    // cache: its reads use the answers of the last read of the line.
    assert_eq!(s.g_nodes[child].fixed, FixedState::FIXED);
    assert_eq!(s.globals.geometry_counter, counter + 1);
    assert_eq!(s.geometry(child).creation_number, s.geometry(line).creation_number);
    assert!(s.geometry(child).frustum_reads && !s.geometry(line).frustum_reads);
    assert_eq!(s.cached_value(child), None);
    assert_eq!(s.read_value(child), s.geometry(line).answers);
    // The bond and the origins of the distance 11 are on the child.
    assert_eq!((bonds(&s, child), bonds(&s, line)), (vec![11], vec![10]));
    let origins = |g: Id<GNode>| -> Vec<usize> {
        s.g_nodes[g]
            .app_d_nodes
            .iter()
            .map(|&d| s.d_nodes[d].app.addr())
            .collect()
    };
    assert_eq!((origins(child), origins(line)), (vec![11], vec![10]));
    assert!(!s.system_node(child));
}

#[test]
fn the_refresh_of_a_call_reads_the_parent_one_time() {
    let (mut s, _) = shared_line();
    s.partition();
    let stack = vec![s.partition_list[0], s.partition_list[1], s.main];
    s.update_cache(&stack, ManagerCall::RE_EVALUATE, 15);
    let reads: Vec<String> = s
        .app
        .take_log()
        .into_iter()
        .filter(|line| line.starts_with("line_") || line.starts_with("point_"))
        .collect();
    // P1 reads the line through the child. P2 holds the line, but the flag of the call stops a second read.
    assert_eq!(
        reads,
        ["line_point(1)", "line_direction(1)", "point_point(3)", "point_point(2)"]
    );
    assert_eq!(s.flagged_parents, None);
}

#[test]
fn undo_splits_gives_the_bonds_back_and_erases_the_child_with_no_callback() {
    let (mut s, g) = shared_line();
    let line = g[0];
    s.partition();
    let (p1, p2) = (s.partition_list[0], s.partition_list[1]);
    let child = s.g_nodes[line].part_children[0];
    let geometries = s.geometries.len();
    s.app.take_log();
    // The merge of the two partitions calls `undo_splits` on the result.
    let t = s.merge(p1, p2);
    assert!(!s.g_nodes.contains(child));
    assert_eq!(s.geometries.len(), geometries - 1);
    assert!(s.g_nodes[line].part_children.is_empty());
    // The active bond of the child goes to the head of the bond list of the line.
    assert_eq!(bonds(&s, line), [11, 10]);
    assert_eq!(s.g_nodes[line].app_d_nodes.len(), 2);
    assert_eq!(unknown(&s, t).iter().filter(|&&a| a == 1).count(), 1);
    assert!(s.app.take_log().iter().all(|l| !l.starts_with("erased_node")));
}

#[test]
fn the_erase_of_a_shared_line_erases_its_part_child_first() {
    let (mut s, g) = shared_line();
    let line = g[0];
    s.partition();
    let (p1, p2) = (s.partition_list[0], s.partition_list[1]);
    let child = s.g_nodes[line].part_children[0];
    s.app.take_log();
    s.erase_g(line);
    assert!(!s.g_nodes.contains(child) && !s.g_nodes.contains(line));
    let erased: Vec<String> = s
        .app
        .take_log()
        .into_iter()
        .filter(|l| l.starts_with("erased_node"))
        .collect();
    // The distance 11 of the child, then the distance 10 and the line. The child sends no callback.
    assert_eq!(erased.len(), 3);
    assert!(erased[0].contains(", 11)") && erased[2].contains(", 1)"));
    assert_eq!(s.repartition, [p1, p2]);
}

#[test]
fn the_delete_after_a_part_child_sends_no_callback_for_the_child() {
    let (mut s, _) = shared_line();
    s.partition();
    s.app.take_log();
    let log = s.delete().take_log();
    let erased = log.iter().filter(|l| l.starts_with("erased_node")).count();
    assert_eq!(erased, 5);
}

#[test]
fn a_part_child_sends_no_status() {
    let (mut s, g) = shared_line();
    s.partition();
    let p1 = s.partition_list[0];
    let child = s.g_nodes[g[0]].part_children[0];
    // A changed status of the child: the output of the parent node would send `g_status`.
    s.g_nodes[child].status = 1;
    s.g_nodes[child].underdefined = 0;
    s.app.take_log();
    s.output_partition(p1, false);
    assert!(
        s.app
            .take_log()
            .iter()
            .all(|l| !l.starts_with("g_status") && !l.starts_with("new_underdefined_status"))
    );
}
