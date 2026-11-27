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
    // The measured +296 of the directed d node, and the data +120 of the five nodes. The original gives
    // 0x2200_0000 to the two PARALLEL nodes: [`DimensionData::new`] of `construct_plain_d_node` does not write bit 29
    // of the data constructor (0x383d00), and the bit has no effect on a type with no value.
    assert_eq!(s.d_nodes[directed].flags, 0x100);
    assert_eq!(
        system.map(|x| s.d_nodes[x].data.flags),
        [0x0200_0000, 0x2000_0000, 0x2000_0000, 0x0200_0000, 0x3200_0001]
    );
    assert_eq!(s.d_nodes[directed].data.value(), 1.0);
    assert_eq!(
        s.d_nodes[directed].directed_class,
        Some(DirectedClass::Directed {
            original: d,
            supports: [Some(s1), Some(s2)]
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
    s.prepare_distance_for_resolve(d);
}
