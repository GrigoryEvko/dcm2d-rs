//! The tests of the levels of `resolve_level` (0x9141f0) with two bonds: the COINCIDENT test of a line in L443
//! (0x916adb), and an internal equal dimension in GEN (0x914db7).

use dcm_types::AppPtr;
use dcm_types::enums::DType;

use super::End;
use crate::model::arena::Id;
use crate::system::System;
use crate::system::equal_distance::tests::{B4, model};
use crate::system::nodes::{DNode, GNode};
use crate::system::test_app::{Shape, TestApp};

/// The line 14 of `x2_comsol_polygon` at the step 280, with the COINCIDENT 17 to the point 16 and the COINCIDENT 15
/// to the point 12. The result is the system, the line, and the two ends of the stack in the measured order.
fn line_on_two_points() -> (System<TestApp>, Id<GNode>, [End; 2]) {
    let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
    s.app.shapes.insert(
        14,
        Shape::Line([1.2, 2.3], [-0.799_999_999_999_999_9, -1.299_999_999_999_999_8]),
    );
    s.app.shapes.insert(16, Shape::Point([0.4, 1.0]));
    s.app.shapes.insert(12, Shape::Point([1.2, 2.3]));
    let [line, p16, p12] = [14, 16, 12].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"));
    let coincident = |s: &mut System<TestApp>, ad: usize, point: Id<GNode>| -> Id<DNode> {
        s.app.dimensions.insert(ad, (DType::Coincident, 0.0));
        s.add_d(AppPtr::from_addr(ad), line, point).expect("a COINCIDENT")
    };
    let d17 = coincident(&mut s, 17, p16);
    let d15 = coincident(&mut s, 15, p12);
    let ends = [End { d: d17, other: p16 }, End { d: d15, other: p12 }];
    (s, line, ends)
}

/// Measured with `gdb` in the steps 280 and 362 of `x2_comsol_polygon`: the lines 14, 10, and 18, each with two
/// COINCIDENT bonds to points, take the test at 0x916adb with e1 = e2 = the line and a class more than 0 (8, 7, and
/// 10 at the step 280). The result is 3 (0x916b25). With the class 0, the result is 2 + `angle(d2)` = 2.
#[test]
fn a_line_with_two_coincident_bonds_in_a_class_gets_the_level_3() {
    let (mut s, line, [e1, e2]) = line_on_two_points();
    assert_eq!(s.own_end(e1), line, "the own end of a stack bond is the line");
    assert_eq!(s.own_end(e2), line);
    assert_eq!(s.level_l443(line, e1, e2, false), 2, "the class 0");
    s.g_nodes[line].identity_class = 8;
    assert_eq!(s.level_l443(line, e1, e2, false), 3);
    assert_eq!(s.level_l443(line, e1, e2, true), 3);
}

/// The test reads the classes of the own ends, not of the partners: a class of the points only gives 2.
#[test]
fn the_class_of_the_partners_does_not_change_the_level_of_the_line() {
    let (mut s, line, [e1, e2]) = line_on_two_points();
    s.g_nodes[e1.other].identity_class = 4;
    s.g_nodes[e2.other].identity_class = 4;
    assert_eq!(s.level_l443(line, e1, e2, false), 2);
}

/// From the disassembly (0x914db7 thru 0x914de2): in GEN, an internal equal dimension (d +288) gives the level 2
/// before the effective types and the rigid supports. The model is `b4_equal_distance` with no fixed point and a
/// DISTANCE 12 from the point 4 to the point 1, thus the point 4 has the internal distance of the pair (3, 4) and
/// the DISTANCE 12.
#[test]
fn an_internal_equal_distance_gives_the_level_2_in_gen() {
    let (mut s, g, _, d11) = model(B4, &[]);
    s.app.dimensions.insert(12, (DType::Distance, 2.0));
    let d12 = s.add_d(AppPtr::from_addr(12), g[3], g[0]).expect("a distance");
    let main = s.main;
    s.process_equal_distance_constraints(main);
    let Some(crate::system::equal_distance::EqualLink::Owner { internal, .. }) = s.d_nodes[d11].equal else {
        panic!("slot 89 gave the d node its equal size");
    };
    assert!(s.an_internal_equal_distance(internal[1]));
    let e1 = End {
        d: internal[1],
        other: g[2],
    };
    let e2 = End { d: d12, other: g[0] };
    assert_eq!(s.level_two_bonds(main, g[3], e1, e2, true), 2);
    assert_eq!(s.level_two_bonds(main, g[3], e2, e1, true), 2);
    assert_eq!(s.level_two_bonds(main, g[3], e1, e2, false), 1, "no want gives 1 first");
}
