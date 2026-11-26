//! The tests of `partition()` and `merge` with the measured runs of the notes (section 120.6).

use super::*;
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
        .map(|g| s.g_nodes[g].geometry.app.addr())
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
#[should_panic(expected = "two parallel or concentric fixed geometries")]
fn two_parallel_fixed_lines_stop() {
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
}

#[test]
#[should_panic(expected = "an identity constraint between two fixed geometries")]
fn an_identity_constraint_between_two_fixed_points_stops() {
    let (mut s, ids) = points(2, &[]);
    s.app.dimensions.insert(9, (DType::Coincident, 0.0));
    s.add_d(AppPtr::from_addr(9), ids[0], ids[1]).expect("a coincidence");
    s.fix(ids[0]);
    s.fix(ids[1]);
    s.partition();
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
#[should_panic(expected = "needs a part child")]
fn a_fixed_line_that_two_groups_share_stops() {
    let mut app = TestApp::default();
    app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
    app.shapes.insert(2, Shape::Point([0.0, 1.0]));
    app.shapes.insert(3, Shape::Point([5.0, 1.0]));
    app.dimensions.insert(8, (DType::Distance, 1.0));
    app.dimensions.insert(9, (DType::Distance, 1.0));
    let mut s = System::new(app, 1.0e-8, 1000.0);
    let g: Vec<_> = (1..=3)
        .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
        .collect();
    s.add_d(AppPtr::from_addr(8), g[1], g[0]).expect("a distance");
    s.add_d(AppPtr::from_addr(9), g[2], g[0]).expect("a distance");
    s.fix(g[0]);
    s.partition();
}

#[test]
#[should_panic(expected = "two fixed geometries in two groups")]
fn two_fixed_geometries_in_two_groups_stop() {
    let (mut s, ids) = points(2, &[]);
    s.fix(ids[0]);
    s.fix(ids[1]);
    s.partition();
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

#[test]
#[should_panic(expected = "two identical fixed geometries")]
fn two_identical_fixed_points_stop() {
    let mut app = TestApp::default();
    app.shapes.insert(1, Shape::Point([1.0, 2.0]));
    app.shapes.insert(2, Shape::Point([1.0, 2.0]));
    let mut s = System::new(app, 1.0e-8, 1000.0);
    let g: Vec<_> = (1..=2)
        .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a point"))
        .collect();
    s.fix(g[0]);
    s.fix(g[1]);
    s.partition();
}
