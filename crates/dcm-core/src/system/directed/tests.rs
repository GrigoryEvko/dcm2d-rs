//! The tests of the directed distances, with the state of `x2_fixed_direction` that `gdb` gave at the start of
//! the destructor of `DCM2_directed_distance_constructor` (0x3ba990).

use super::*;
use crate::model::dimension::DirectedRecord;
use crate::model::geometry::GeometryValue;
use crate::system::edit::status_slot;
use crate::system::test_app::{Shape, TestApp};
use dcm_types::AppPtr;
use dcm_types::enums::DType;

/// The model of `x2_fixed_direction`: the fixed point 1 at (0, 0), the free point 2 at (0.3, 0.8), and the
/// DISTANCE 3 of the value 1 between them, with the directed record of the fixed direction (0, 1).
fn system() -> (System<TestApp>, [Id<GNode>; 2], Id<DNode>) {
    let mut app = TestApp::default();
    app.shapes.insert(1, Shape::Point([0.0, 0.0]));
    app.shapes.insert(2, Shape::Point([0.3, 0.8]));
    app.dimensions.insert(3, (DType::Distance, 1.0));
    let mut s = System::new(app, 1.0e-8, 1000.0);
    let p1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
    let p2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
    s.fix(p1);
    let d = s.add_d(AppPtr::from_addr(3), p1, p2).expect("a distance");
    s.d_nodes[d].data.directed = Some(DirectedRecord {
        kind: FIXED_DIRECTION,
        direction: Vec2::new(0.0, 1.0),
        line: None,
    });
    (s, [p1, p2], d)
}

/// The base point and the direction of the cached line value of `g`.
fn line_of(s: &System<TestApp>, g: Id<GNode>) -> (Vec2, Vec2) {
    match s.geometry(g).cached {
        Some(GeometryValue::Line { point, direction }) => (point, direction),
        other => panic!("a line value, not {other:?}"),
    }
}

/// The geometry nodes of the two bonds of `d`.
fn ends(s: &System<TestApp>, d: Id<DNode>) -> [Id<GNode>; 2] {
    s.d_nodes[d].bonds.map(|h| s.bonds[h].g_node)
}

#[test]
fn the_walk_gives_false_with_no_directed_record() {
    let (mut s, _, d) = system();
    s.d_nodes[d].data.directed = None;
    let main = s.main;
    let list = s.partitions[main].dimensions;
    assert!(!s.process_directed_distances_of(list));
    assert_eq!(s.d_directed_distance(d), (0, Vec2::ZERO));
    assert!(s.d_lists[s.partitions[main].system_dimensions].is_empty());
}

#[test]
fn a_fixed_direction_makes_three_lines_in_the_measured_sequence() {
    let (mut s, [p1, p2], d) = system();
    let main = s.main;
    let fixed = s.partitions[main].global_data.fixed;
    let list = s.partitions[main].dimensions;
    let before = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[main].unknown);
    assert!(s.process_directed_distances_of(list));
    assert_eq!(s.partitions[main].global_data.fixed, fixed + 1);
    let unknown = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[main].unknown);
    let [l2, l1, f, a, b] = unknown[..] else {
        panic!("five g nodes, not {unknown:?}")
    };
    // The three lines go to the head of the list. The partition of `re_evaluate` gave (p1, p2) in the original.
    assert_eq!(before, [a, b]);
    assert!(before.contains(&p1) && before.contains(&p2));
    assert_eq!(
        [l2, l1, f].map(|g| s.geometry(g).creation_number),
        [5, 4, 3].map(|n| n + s.geometry(p2).creation_number - 2)
    );
    assert_eq!(s.g_nodes[f].fixed, FixedState::FIXED);
    assert_eq!(s.g_nodes[l1].fixed, FixedState::FREE);
    // The bits of `gdb` at the entry of `DCM2_new_internal_line` (0x662a70) and `new_dir_dist_line` (0x3bbb80).
    let normal = (1.0_f64.to_bits(), (-0.0_f64).to_bits());
    let (point, direction) = line_of(&s, f);
    assert_eq!(
        (point.x.to_bits(), point.y.to_bits()),
        (0x3fc9_b089_a027_5255, 0x3fe1_205b_c01a_36e3)
    );
    assert_eq!((direction.x.to_bits(), direction.y.to_bits()), normal);
    for (line, at) in [(l1, Vec2::ZERO), (l2, Vec2::new(0.3, 0.8))] {
        let (point, direction) = line_of(&s, line);
        assert_eq!(point, at);
        assert_eq!((direction.x.to_bits(), direction.y.to_bits()), normal);
        assert_eq!(s.g_nodes[line].depth, -1);
    }
    assert_eq!(
        s.g_nodes[l1].dir_dist_line,
        Some(DirDistLine {
            d_node: d,
            first: true,
            second: false
        })
    );
    assert_eq!(
        s.g_nodes[l2].dir_dist_line,
        Some(DirDistLine {
            d_node: d,
            first: false,
            second: false
        })
    );
    assert_eq!(s.g_nodes[f].dir_dist_line, None);
}

#[test]
fn a_fixed_direction_makes_five_d_nodes_in_the_measured_sequence() {
    let (mut s, [p1, p2], d) = system();
    let main = s.main;
    let list = s.partitions[main].dimensions;
    s.process_directed_distances_of(list);
    let unknown = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[main].unknown);
    let [l2, l1, f, ..] = unknown[..] else {
        panic!("five g nodes")
    };
    let system = nodes_of(&s.d_nodes, &s.d_lists, s.partitions[main].system_dimensions);
    let [fl1, s2, s1, l1l2, directed] = system[..] else {
        panic!("five d nodes, not {system:?}")
    };
    let system = [fl1, s2, s1, l1l2, directed];
    let first = s.d_nodes[d].creation_number;
    assert_eq!(
        system.map(|x| s.d_nodes[x].creation_number),
        [5, 4, 3, 2, 1].map(|n| first + n)
    );
    let kinds = system.map(|x| s.d_nodes[x].kind);
    use ConstraintKind as K;
    assert_eq!(
        kinds,
        [K::PARALLEL, K::COINCIDENT, K::COINCIDENT, K::PARALLEL, K::DISTANCE]
    );
    assert_eq!(ends(&s, fl1), [f, l1]);
    assert_eq!(ends(&s, s2), [l2, p2]);
    assert_eq!(ends(&s, s1), [l1, p1]);
    assert_eq!(ends(&s, l1l2), [l1, l2]);
    assert_eq!(ends(&s, directed), [l1, l2]);
    // The measured +296 of the directed d node, and the measured data +120 of the five nodes. The two PARALLEL nodes
    // have bit 29 of the data constructor (0x383d00) too.
    assert_eq!(s.d_nodes[directed].flags, 0x100);
    assert_eq!(
        system.map(|x| s.d_nodes[x].data.flags),
        [0x2200_0000, 0x2000_0000, 0x2000_0000, 0x2200_0000, 0x3200_0001]
    );
    assert_eq!(s.d_nodes[directed].data.value(), 1.0);
    assert_eq!(
        s.d_nodes[directed].directed_class,
        Some(DirectedClass::Directed {
            original: d,
            supports: [Some(s1), Some(s2)],
            readout: None,
        })
    );
    assert_eq!(
        s.d_nodes[s1].directed_class,
        Some(DirectedClass::Support { original: d })
    );
    assert!(s.d_is_directed(directed) && !s.d_is_directed(d));
    assert!(!s.d_directed(directed));
    assert_eq!(s.directed_d_node_of(d), Some(directed));
    // The original: two passive bonds and the internal status 11.
    assert!(s.d_nodes[d].bonds.iter().all(|&h| s.bonds[h].passive));
    assert_eq!(s.d_nodes[d].s_status[status_slot(s.globals.apply_state.0)], 11);
    assert_eq!(s.d_directed_distance(directed), (0, Vec2::ZERO));
}

#[test]
fn the_direction_for_the_fixed_line_is_opposite_only_for_the_alignment_2() {
    let (s, _, d) = system();
    let mut c = s.new_constructor(d, FIXED_DIRECTION, Vec2::new(0.6, 0.8));
    assert_eq!(c.direction_for_fixed_line(), Vec2::new(0.6, 0.8));
    c.alignment = 2;
    assert_eq!(c.direction_for_fixed_line(), Vec2::new(-0.6, -0.8));
}

#[test]
#[should_panic(expected = "construct_wrt_line of a distance with a reference line (0x3bd590)")]
fn a_reference_line_stops_with_a_named_panic() {
    let (mut s, _, d) = system();
    let mut c = s.new_constructor(d, 2, Vec2::new(1.0, 0.0));
    s.construct_directed_distance(&mut c);
}

#[test]
#[should_panic(expected = "DCM2_dir_dist_constructor_better of a dd alignment (0x3ba790)")]
fn a_dd_alignment_stops_with_a_named_panic() {
    let (mut s, _, d) = system();
    s.d_nodes[d].data.dd_alignment_state = 1;
    let _ = s.globals.options.set_key(1_038_100, 1, || false);
    s.prepare_distance_for_resolve(d);
}

/// The model of [`system`] with the dd alignment 1 and option 10440 off (COMSOL sets it to 0, as in
/// `x2_comsol_pattern`), after the construction of slot 89.
fn aligned() -> (System<TestApp>, Id<DNode>, [Id<GNode>; 2]) {
    let (mut s, points, d) = system();
    s.d_nodes[d].data.dd_alignment_state = 1;
    let _ = s
        .globals
        .options
        .set_key(crate::options::keys::DIRECTED_DISTANCE_MODE, 0, || false);
    let _ = s.app.take_log();
    s.prepare_distance_for_resolve(d);
    (s, d, points)
}

/// The clean-up of a partition (the reset of the next full solve) erases the internal pattern node of the dd
/// alignment, after the erase of the system dimension list and of the system radius list.
#[test]
fn the_clean_up_of_a_dd_alignment_erases_the_internal_pattern_node() {
    let (mut s, _, _) = aligned();
    let main = s.main;
    let internal_pattern = |s: &System<TestApp>| {
        s.g_nodes
            .iter()
            .any(|(_, n)| n.pattern.is_some() && s.geometries[n.geometry].internal)
    };
    assert!(internal_pattern(&s), "the construction makes the internal pattern node");
    s.clean_up_nodes(main);
    assert!(!internal_pattern(&s), "the clean-up erases the internal pattern node");
    assert!(nodes_of(&s.d_nodes, &s.d_lists, s.partitions[main].system_dimensions).is_empty());
}

/// Without option 1038100, the plain constructor takes a dd alignment, and its slot 2 follows the PERPENDICULAR of F and
/// L1: the nodes of `add_pattern_constraints` in the sequence that `gdb` measured in `x2_comsol_pattern`.
#[test]
fn a_dd_alignment_makes_a_linear_pattern_between_the_two_lines() {
    let (mut s, d, [p1, p2]) = aligned();
    assert!(s.app.take_log().is_empty(), "the construction makes no callback");
    let main = s.main;
    let k = status_slot(s.globals.apply_state.0);
    let system = nodes_of(&s.d_nodes, &s.d_lists, s.partitions[main].system_dimensions);
    let [d3, d2, d1, patterned, parallel, perpendicular, s2, s1, directed] = system[..] else {
        panic!("nine d nodes, not {system:?}")
    };
    let first = s.d_nodes[d].creation_number;
    let nodes = [directed, s1, s2, perpendicular, parallel, patterned, d1, d2, d3];
    assert_eq!(
        nodes.map(|x| s.d_nodes[x].creation_number),
        [1, 2, 3, 4, 5, 6, 7, 8, 9].map(|n| first + n)
    );
    assert_eq!(nodes.map(|x| s.d_nodes[x].kind.0), [0, 6, 6, 5, 4, 16, 42, 42, 42]);
    let unknown = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[main].unknown);
    let [star, pattern, l2, l1, f, ..] = unknown[..] else {
        panic!("five new g nodes, not {unknown:?}")
    };
    assert_eq!(ends(&s, perpendicular), [f, l1]);
    assert_eq!(ends(&s, parallel), [pattern, f]);
    assert_eq!(ends(&s, patterned), [l1, l2]);
    assert_eq!(ends(&s, s1), [l1, p1]);
    assert_eq!(ends(&s, s2), [l2, p2]);
    assert_eq!(s.star_d_nodes(star), [d1, d2, d3]);
    assert_eq!(s.d_nodes[patterned].star, Some(star));
    // The pattern node: the next geometry number, the reference F, and the direction of F as its axis.
    assert_eq!(s.geometry(pattern).creation_number, s.geometry(l2).creation_number + 1);
    assert!(s.geometry(pattern).internal);
    assert_eq!(s.g_nodes[pattern].pattern.as_ref().map(|data| data.reference), Some(f));
    let geometry = s.geometry(pattern).pattern.expect("a pattern geometry");
    assert_eq!((geometry.axis, geometry.value), (line_of(&s, f).1, 1.0));
    assert!(s.g_nodes[pattern].app_d_nodes.is_empty(), "a system d node");
    // The measured rows, statuses, data flags, and multiplier.
    assert_eq!([patterned, d1, d2, d3].map(|x| s.d_nodes[x].rows), [2, 2, 2, 2]);
    assert_eq!(s.d_nodes[patterned].s_status, [15, 1, 1]);
    for x in [directed, d] {
        assert_eq!(s.d_nodes[x].s_status[k], 14);
        assert!(s.d_nodes[x].bonds.iter().all(|&h| s.bonds[h].passive));
    }
    assert_eq!(
        [patterned, parallel, d3].map(|x| s.d_nodes[x].data.flags),
        [0x2200_0000, 0x2200_00d0, 0x2000_0000]
    );
    assert_eq!(s.d_nodes[patterned].data.roots, [1, 1]);
    let data = *s.patterned_d(patterned).expect("the patterned data");
    assert_eq!((data.multiplier, data.internal_multiplier), (1, Some(1)));
    // The directed r node: the type 27 with the value of the original in the system radius list.
    let radii = s.system_radius_list(main);
    let [r] = nodes_of(&s.r_nodes, &s.r_lists, radii)[..] else {
        panic!("one r node")
    };
    let node = &s.r_nodes[r];
    assert_eq!(
        (node.kind.0, node.g_node, node.directed, node.creation_number),
        (27, pattern, Some(d), first + 10)
    );
    assert_eq!((node.data.value(), node.data.flags), (1.0, 0x3000_0001));
    assert_eq!(node.s_status, [1, 1, 1]);
    assert!(matches!(
        s.d_nodes[directed].directed_class,
        Some(DirectedClass::Directed { readout: Some(x), .. }) if x == r
    ));
    // The loop: the d stack from the third star d node, and the r node of the fourth stack.
    assert_eq!(
        s.partitions[main].plan.directed_loops,
        [DirectedLoop {
            origin: d,
            members: vec![d3, parallel, perpendicular, s2, s1],
            readouts: vec![r],
        }]
    );
}

#[test]
#[should_panic(expected = "DCM2_directed_r_node::from_directed (slot 170) (0x944730)")]
fn a_base_slot_of_the_directed_r_node_stops_at_its_override() {
    let (s, ..) = aligned();
    let main = s.main;
    let radii = s.partitions[main].system_radii.expect("the system radius list");
    let r = s.r_lists[radii].head().expect("the directed r node");
    s.stop_at_directed_r_override(r, 107);
    s.stop_at_directed_r_override(r, 170);
}

#[test]
#[should_panic(expected = "construct_fixed_direction with the dd alignment 2 (0x3bcfc0)")]
fn the_dd_alignment_2_stops_with_a_named_panic() {
    let (mut s, _, d) = system();
    s.d_nodes[d].data.dd_alignment_state = 2;
    let _ = s
        .globals
        .options
        .set_key(crate::options::keys::DIRECTED_DISTANCE_MODE, 0, || false);
    s.prepare_distance_for_resolve(d);
}

#[test]
#[should_panic(expected = "the pattern value of a localising mode in add_pattern_constraints (0x3bdbb0)")]
fn a_localising_mode_stops_in_add_pattern_constraints() {
    let (mut s, _, d) = system();
    s.d_nodes[d].data.dd_alignment_state = 1;
    let _ = s
        .globals
        .options
        .set_key(crate::options::keys::DIRECTED_DISTANCE_MODE, 0, || false);
    let main = s.main;
    s.partitions[main].mode = 4;
    s.prepare_distance_for_resolve(d);
}

#[test]
#[should_panic(expected = "constrain_dd_alignment (slot 2) with option 10440 on (0x3be880)")]
fn a_dd_alignment_with_the_directed_distance_mode_stops_before_the_half_spaces() {
    let (mut s, _, d) = system();
    s.d_nodes[d].data.dd_alignment_state = 1;
    s.prepare_distance_for_resolve(d);
}

/// The system after the construction: the system, the original DISTANCE, the directed d node, the lines
/// (F, L1, L2), and the two points.
type Constructed = (System<TestApp>, Id<DNode>, Id<DNode>, [Id<GNode>; 3], [Id<GNode>; 2]);

/// Build the model of [`system`] and run the construction.
fn constructed() -> Constructed {
    let (mut s, points, d) = system();
    let main = s.main;
    let list = s.partitions[main].dimensions;
    s.process_directed_distances_of(list);
    let directed = s.directed_d_node_of(d).expect("a directed d node");
    let unknown = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[main].unknown);
    let lines = [unknown[2], unknown[1], unknown[0]];
    (s, d, directed, lines, points)
}

#[test]
fn find_fixed_in_set_finds_the_fixed_line_through_the_parallels() {
    let (s, _, _, [f, l1, l2], [_, p2]) = constructed();
    assert_eq!(s.find_fixed_in_set(l1, &mut Vec::new()), Some(f));
    assert_eq!(s.find_fixed_in_set(l2, &mut Vec::new()), Some(f));
    assert_eq!(s.find_fixed_in_set(f, &mut Vec::new()), Some(f));
    // A node of the present path gives no result.
    assert_eq!(s.find_fixed_in_set(l1, &mut vec![l1]), None);
    assert_eq!(s.find_fixed_in_set(p2, &mut vec![p2]), None);
}

#[test]
fn a_line_with_one_fixed_point_is_not_a_parallel_fixed_line() {
    let (s, _, _, [f, ..], [p1, p2]) = constructed();
    assert!(s.coi_to_parallel_fixed_line(p1, f).is_none());
    assert!(s.coi_to_parallel_fixed_line(p2, f).is_none());
}

/// The fixed points 1 at (0, 0) and 2 at (2, 0), the line 3 through them with the COINCIDENT d nodes 4 and 5, the
/// free point 6 with the COINCIDENT 7 to the line, and the two fixed lines 8 (horizontal) and 9 (vertical).
#[test]
fn two_fixed_points_give_the_direction_of_a_line() {
    let mut app = TestApp::default();
    app.shapes.insert(1, Shape::Point([0.0, 0.0]));
    app.shapes.insert(2, Shape::Point([2.0, 0.0]));
    app.shapes.insert(3, Shape::Line([0.0, 0.0], [1.0, 0.0]));
    app.shapes.insert(6, Shape::Point([1.0, 0.0]));
    app.shapes.insert(8, Shape::Line([0.0, 2.0], [1.0, 0.0]));
    app.shapes.insert(9, Shape::Line([0.0, 2.0], [0.0, 1.0]));
    for k in [4, 5, 7] {
        app.dimensions.insert(k, (DType::Coincident, 0.0));
    }
    let mut s = System::new(app, 1.0e-8, 1000.0);
    let [a, b, line, g, horizontal, vertical] =
        [1, 2, 3, 6, 8, 9].map(|k| s.add_g(AppPtr::from_addr(k)).expect("a geometry"));
    for x in [a, b, horizontal, vertical] {
        s.fix(x);
    }
    let sa = s.add_d(AppPtr::from_addr(4), a, line).expect("a COINCIDENT");
    let sb = s.add_d(AppPtr::from_addr(5), b, line).expect("a COINCIDENT");
    let coincident = s.add_d(AppPtr::from_addr(7), g, line).expect("a COINCIDENT");
    let (nodes, d_nodes) = s
        .coi_to_parallel_fixed_line(g, horizontal)
        .expect("a line parallel to the fixed line");
    assert_eq!(nodes, [g, line]);
    assert_eq!(d_nodes.len(), 3);
    assert_eq!(d_nodes[0], coincident);
    assert!(d_nodes.contains(&sa) && d_nodes.contains(&sb));
    assert!(s.coi_to_parallel_fixed_line(g, vertical).is_none());
}

#[test]
fn mark_unresolvable_does_not_change_the_statuses_of_the_measured_model() {
    let (mut s, d, directed, ..) = constructed();
    let k = status_slot(s.globals.apply_state.0);
    let before = s.d_nodes[d].s_status[k];
    let main = s.main;
    s.mark_unresolvable_directed_distances(main);
    assert_eq!(s.d_nodes[d].s_status[k], before);
    // The measured internal statuses of the directed d node at the end of the construction: 1, 1, 1.
    assert_eq!(s.d_nodes[directed].s_status, [1, 1, 1]);
}

#[test]
fn the_output_status_goes_to_the_original_and_not_to_the_directed_d_node() {
    let (mut s, d, directed, ..) = constructed();
    let k = status_slot(s.globals.apply_state.0);
    let (_, supports) = s.directed_parts(directed);
    for x in [directed, supports[0], supports[1]] {
        s.d_nodes[x].s_status[k] = 11;
    }
    s.d_nodes[supports[1]].s_status[k] = 10;
    let expected = s.d_dcm_status(supports[1]);
    s.directed_set_output_status(directed);
    assert_eq!(s.d_nodes[d].status, expected);
    assert_eq!(s.d_nodes[directed].status, 0);
}

#[test]
fn the_support_distance_is_the_projection_of_the_two_points() {
    let (mut s, d, directed, ..) = constructed();
    let (measured, m) = s.measure_support_hp_dist(directed, Vec2::new(0.0, 2.0));
    assert!(measured);
    assert_eq!(m, 0.8);
    assert_eq!(s.measure_directed_distance(d), (true, 0.8));
    // The dd alignment state 2 gives −m, and the state 1 gives m.
    s.d_nodes[d].data.dd_alignment_state = 2;
    assert_eq!(s.measure_support_hp_dist(directed, Vec2::new(0.0, -1.0)).1, 0.8);
    s.d_nodes[d].data.dd_alignment_state = 1;
    assert_eq!(s.measure_support_hp_dist(directed, Vec2::new(0.0, -1.0)).1, -0.8);
    s.d_nodes[d].data.dd_alignment_state = 0;
    assert!(s.directed_distance_satisfied(d, 0.8));
    assert!(!s.directed_distance_satisfied(d, 1.0));
    assert!(s.distance_satisfied(d, -0.8));
}

#[test]
fn the_points_need_no_reset_and_no_help_point() {
    let (s, _, directed, ..) = constructed();
    s.check_directed_reset_for_compute(directed);
    s.directed_update_help_points(directed);
}

#[test]
#[should_panic(expected = "DCM2_directed_d_node::reset_for_compute (slot 189) (0x3feaa0)")]
fn a_slot_of_the_directed_class_stops_the_base_function() {
    let (s, _, directed, ..) = constructed();
    s.stop_at_override(directed, 189);
}

#[test]
#[should_panic(expected = "DCM2_directed_support_d_node::support_help_point (slot 260) (0x416210)")]
fn a_slot_of_the_support_class_stops_the_base_function() {
    let (s, _, directed, ..) = constructed();
    let (_, supports) = s.directed_parts(directed);
    s.stop_at_override(supports[0], 260);
}

#[test]
fn find_fixed_line_tests_only_the_fixed_lines() {
    let (mut s, _, d) = system();
    s.app.shapes.insert(5, Shape::Line([0.0, 0.5], [1.0, 0.0]));
    let line = s.add_g(AppPtr::from_addr(5)).expect("a line");
    let c = s.new_constructor(d, FIXED_DIRECTION, Vec2::new(0.0, 1.0));
    let (x, y) = (Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0));
    use ConstraintKind as K;
    // A free line is not a result.
    assert_eq!(s.find_fixed_line(&c, y, K::PERPENDICULAR, false), None);
    s.fix(line);
    assert_eq!(s.find_fixed_line(&c, y, K::PERPENDICULAR, false), Some(line));
    assert_eq!(s.find_fixed_line(&c, x, K::PERPENDICULAR, false), None);
    assert_eq!(s.find_fixed_line(&c, x, K::PARALLEL, true), Some(line));
    assert_eq!(
        s.find_fixed_line(&c, Vec2::new(-2.0, 0.0), K::PARALLEL, false),
        Some(line)
    );
    assert_eq!(s.find_fixed_line(&c, Vec2::new(-2.0, 0.0), K::PARALLEL, true), None);
    assert_eq!(s.find_fixed_line(&c, y, K::DISTANCE, false), None);
}

#[test]
fn a_fixed_line_of_the_unknown_list_replaces_the_new_fixed_line() {
    let (mut s, [p1, p2], _) = system();
    s.app.shapes.insert(5, Shape::Line([0.0, 0.5], [1.0, 0.0]));
    let line = s.add_g(AppPtr::from_addr(5)).expect("a line");
    s.fix(line);
    let main = s.main;
    let fixed = s.partitions[main].global_data.fixed;
    let list = s.partitions[main].dimensions;
    assert!(s.process_directed_distances_of(list));
    // `constrain_to_existing_line` finds no line through p1 or p2, thus the construction is the construction of a
    // new fixed line, with the existing line as F and with no new fixed line.
    assert_eq!(s.partitions[main].global_data.fixed, fixed);
    let unknown = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[main].unknown);
    let [l2, l1, ..] = unknown[..] else {
        panic!("two new g nodes, not {unknown:?}")
    };
    assert_eq!(unknown.len(), 5);
    let system = nodes_of(&s.d_nodes, &s.d_lists, s.partitions[main].system_dimensions);
    let [fl1, s2, s1, l1l2, _] = system[..] else {
        panic!("five d nodes, not {system:?}")
    };
    assert_eq!(ends(&s, fl1), [line, l1]);
    assert_eq!(s.d_nodes[fl1].kind, ConstraintKind::PARALLEL);
    assert_eq!(ends(&s, s2), [l2, p2]);
    assert_eq!(ends(&s, s1), [l1, p1]);
    assert_eq!(ends(&s, l1l2), [l1, l2]);
}

/// The point 1 at (0, 0), the line 2 with the base point `base` and the direction `direction`, the COINCIDENT 3 of
/// the point and the line, and the fixed line 4 through (0, 2) with the direction (1, 0). The result is the system,
/// the point, and the fixed line.
fn line_through(base: [f64; 2], direction: [f64; 2]) -> (System<TestApp>, Id<GNode>, Id<GNode>) {
    let mut app = TestApp::default();
    app.shapes.insert(1, Shape::Point([0.0, 0.0]));
    app.shapes.insert(2, Shape::Line(base, direction));
    app.shapes.insert(4, Shape::Line([0.0, 2.0], [1.0, 0.0]));
    app.dimensions.insert(3, (DType::Coincident, 0.0));
    let mut s = System::new(app, 1.0e-8, 1000.0);
    let point = s.add_g(AppPtr::from_addr(1)).expect("a point");
    let line = s.add_g(AppPtr::from_addr(2)).expect("a line");
    let fixed = s.add_g(AppPtr::from_addr(4)).expect("a line");
    s.fix(fixed);
    s.add_d(AppPtr::from_addr(3), point, line).expect("a COINCIDENT");
    (s, point, fixed)
}

#[test]
fn directed_line_through_ignores_a_bond_that_is_not_a_coincident_to_a_line() {
    let (mut s, [p1, _], _) = system();
    s.app.shapes.insert(5, Shape::Line([0.0, 0.5], [1.0, 0.0]));
    let line = s.add_g(AppPtr::from_addr(5)).expect("a line");
    // The only bond of p1 is the DISTANCE to the point p2.
    let found = s.directed_line_through(p1, line, Vec2::ZERO, ConstraintKind::PARALLEL);
    assert_eq!(found, None);
}

#[test]
fn directed_line_through_ignores_a_line_with_a_far_base_point() {
    // The line through the point is parallel to F, but its base point (1, 0) is far from h = (0, 0).
    let (mut s, point, fixed) = line_through([1.0, 0.0], [1.0, 0.0]);
    let found = s.directed_line_through(point, fixed, Vec2::ZERO, ConstraintKind::PARALLEL);
    assert_eq!(found, None);
}

#[test]
fn directed_line_through_ignores_a_near_line_that_is_not_parallel() {
    let (mut s, point, fixed) = line_through([0.0, 0.0], [0.0, 1.0]);
    let found = s.directed_line_through(point, fixed, Vec2::ZERO, ConstraintKind::PARALLEL);
    assert_eq!(found, None);
    // A line that is parallel to F fails the perpendicular test.
    let (mut s, point, fixed) = line_through([0.0, 0.0], [1.0, 0.0]);
    let found = s.directed_line_through(point, fixed, Vec2::ZERO, ConstraintKind::PERPENDICULAR);
    assert_eq!(found, None);
}

#[test]
fn directed_line_through_needs_a_parallel_to_the_fixed_line_in_the_set() {
    // The near line is parallel to F, but no PARALLEL joins the set of the line to F.
    let (mut s, point, fixed) = line_through([0.0, 0.0], [1.0, 0.0]);
    let found = s.directed_line_through(point, fixed, Vec2::ZERO, ConstraintKind::PARALLEL);
    assert_eq!(found, None);
    let (mut s, point, fixed) = line_through([0.0, 0.0], [0.0, 1.0]);
    let found = s.directed_line_through(point, fixed, Vec2::ZERO, ConstraintKind::PERPENDICULAR);
    assert_eq!(found, None);
}

#[test]
fn directed_line_through_finds_a_near_line_with_a_parallel_to_the_fixed_line() {
    let (mut s, point, fixed) = line_through([0.0, 0.0], [1.0, 0.0]);
    let coincident = s.bonds[s.active_bonds(point)[0]].d_node;
    let line = s.partner(s.active_bonds(point)[0]);
    s.app.dimensions.insert(6, (DType::Parallel, 0.0));
    let parallel = s.add_d(AppPtr::from_addr(6), line, fixed).expect("a PARALLEL");
    // A COINCIDENT of a point and a line and a PARALLEL have no property bit 0. Thus the walk stays on the line and
    // collects its two bonds.
    let stack = s.collect_bonds_on_set(line);
    let mut collected: Vec<_> = stack.iter().map(|&h| s.bonds[h].d_node).collect();
    collected.sort();
    let mut wanted = vec![coincident, parallel];
    wanted.sort();
    assert_eq!(collected, wanted);
    let found = s.directed_line_through(point, fixed, Vec2::ZERO, ConstraintKind::PARALLEL);
    assert_eq!(found, Some((line, coincident)));
}

#[test]
fn the_loop_of_the_construction_has_the_measured_member_sequence() {
    let (s, d, directed, ..) = constructed();
    let main = s.main;
    let system = nodes_of(&s.d_nodes, &s.d_lists, s.partitions[main].system_dimensions);
    let [fl1, s2, s1, l1l2, last] = system[..] else {
        panic!("five d nodes, not {system:?}")
    };
    assert_eq!(last, directed);
    assert_eq!(
        s.partitions[main].plan.directed_loops,
        [DirectedLoop {
            origin: d,
            members: vec![directed, fl1, s2, s1, l1l2],
            readouts: Vec::new(),
        }]
    );
}

#[test]
fn a_second_walk_keeps_the_construction() {
    let (mut s, d, directed, ..) = constructed();
    let main = s.main;
    let list = s.partitions[main].dimensions;
    let system = s.partitions[main].system_dimensions;
    let before = nodes_of(&s.d_nodes, &s.d_lists, system);
    assert!(!s.process_directed_distances_of(list));
    assert_eq!(nodes_of(&s.d_nodes, &s.d_lists, system), before);
    assert_eq!(s.directed_d_node_of(d), Some(directed));
}

#[test]
fn the_refresh_of_the_original_gives_the_new_value_to_the_directed_d_node() {
    let (mut s, d, directed, ..) = constructed();
    s.app.dimensions.insert(3, (DType::Distance, 2.5));
    s.d_nodes[d].data.dd_alignment_state = 3;
    s.update_d_cache(d, false);
    // The measured path of the second solve of `x2_xy_distances`: the refresh that is not full.
    assert_eq!(s.d_nodes[d].data.value().to_bits(), 2.5_f64.to_bits());
    let data = &s.d_nodes[directed].data;
    assert_eq!(data.value().to_bits(), 2.5_f64.to_bits());
    assert_eq!(data.internal_source, Some(2.5));
    assert_eq!(data.dd_alignment_state, 3);
    assert_eq!(
        data.flags & flags::NOT_NEGATIVE,
        s.d_nodes[d].data.flags & flags::NOT_NEGATIVE
    );
}

#[test]
fn the_refresh_of_the_dimension_list_reaches_the_kept_construction() {
    let (mut s, d, directed, ..) = constructed();
    let main = s.main;
    s.app.dimensions.insert(3, (DType::Distance, 1.5));
    // The bonds of the original are passive, but the walk of the dimension list (`Cache_updater::update_cache`,
    // the bit 2 of the mask) refreshes it, as in the second solve of `x2_xy_distances`.
    assert!(s.bonds[s.d_nodes[d].bonds[0]].passive);
    s.refresh_partition_with(main, false, 0, 2);
    assert_eq!(s.d_nodes[directed].data.value().to_bits(), 1.5_f64.to_bits());
}

#[test]
fn the_refresh_copies_the_sign_bit_of_the_original() {
    let (mut s, d, directed, ..) = constructed();
    s.d_nodes[d].data.flags &= !flags::NOT_NEGATIVE;
    s.d_nodes[directed].data.flags |= flags::NOT_NEGATIVE;
    s.update_cache_on_replaced_directed_distances(d);
    assert_eq!(s.d_nodes[directed].data.flags & flags::NOT_NEGATIVE, 0);
    // A directed type 0 in the record does not change the directed d node.
    s.d_nodes[d].data.flags |= flags::NOT_NEGATIVE;
    if let Some(record) = &mut s.d_nodes[d].data.directed {
        record.kind = 0;
    }
    s.update_cache_on_replaced_directed_distances(d);
    assert_eq!(s.d_nodes[directed].data.flags & flags::NOT_NEGATIVE, 0);
    // The directed d node itself is not an original.
    s.update_cache_on_replaced_directed_distances(directed);
    assert_eq!(s.d_nodes[directed].data.flags & flags::NOT_NEGATIVE, 0);
}

#[test]
fn a_record_with_no_reference_line_gives_no_change_to_assess() {
    let (s, d, directed, ..) = constructed();
    assert_eq!(s.directed_reference_line(d), None);
    assert_eq!(s.directed_reference_line(directed), None);
    s.assess_cache_changes_for_directed_distances(d, None);
}

#[test]
#[should_panic(expected = "assess_cache_changes_for_directed_distances with a changed reference line (0x407fe0)")]
fn a_changed_reference_line_stops_assess() {
    let (s, d, ..) = constructed();
    s.assess_cache_changes_for_directed_distances(d, Some(AppPtr::from_addr(9)));
}

#[test]
#[should_panic(expected = "reset_chirality (0x405e60) of a d node with a directed d node")]
fn reset_chirality_of_the_original_stops() {
    let (mut s, d, ..) = constructed();
    s.reset_chirality(d);
}

#[test]
fn the_update_of_a_line_of_the_construction_moves_it_to_its_end() {
    let (mut s, d, _, [_, l1, l2], _) = constructed();
    let [p1, p2] = ends(&s, d);
    let view = s.bond_globals().view;
    s.geometry_mut(l1).cached = Some(GeometryValue::Line {
        point: Vec2::new(5.0, 6.0),
        direction: Vec2::new(0.6, 0.8),
    });
    for line in [l1, l2] {
        s.update_geometry_object(line);
    }
    let normal = (1.0_f64.to_bits(), (-0.0_f64).to_bits());
    for (line, end) in [(l1, p1), (l2, p2)] {
        let (point, direction) = line_of(&s, line);
        assert_eq!(point, s.bond_geometry(end).value(&view));
        assert_eq!((direction.x.to_bits(), direction.y.to_bits()), normal);
    }
}

#[test]
fn the_update_of_a_line_with_an_end_with_no_update_keeps_the_line() {
    let (mut s, d, _, [_, l1, _], _) = constructed();
    let [p1, _] = ends(&s, d);
    let before = Some(GeometryValue::Line {
        point: Vec2::new(5.0, 6.0),
        direction: Vec2::new(0.6, 0.8),
    });
    s.geometry_mut(l1).cached = before;
    s.g_nodes[p1].flags |= crate::system::drag_circle::G_NO_CONCENTRIC_UPDATE;
    s.update_geometry_object(l1);
    assert_eq!(s.geometry(l1).cached, before);
}

#[test]
fn the_clean_up_of_the_original_removes_the_chain() {
    let (mut s, d, ..) = constructed();
    s.clean_up_d_node(d);
    assert_eq!(s.directed_d_node_of(d), None);
    assert_eq!(s.d_nodes[d].directed_class, None);
}
