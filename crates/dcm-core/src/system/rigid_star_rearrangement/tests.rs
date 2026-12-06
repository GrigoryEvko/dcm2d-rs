//! The tests of the rigid star rearrangement, with two points symmetric about a fixed line.

use dcm_types::AppPtr;
use dcm_types::enums::DType;

use super::*;
use crate::system::test_app::{Shape, TestApp};

/// The points 1 (0.5, 1) and 2 (0.5, −1), the fixed line 3 (the x axis), the point 4 (2, 2), a SYMMETRIC of the
/// points 1 and 2 about the line with its star, and a DISTANCE 1.5 from the point 1 to the point 4. The result is the
/// system and the four g nodes.
fn star_system() -> (System<TestApp>, Vec<Id<GNode>>) {
    let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
    s.app.shapes.insert(1, Shape::Point([0.5, 1.0]));
    s.app.shapes.insert(2, Shape::Point([0.5, -1.0]));
    s.app.shapes.insert(3, Shape::Line([0.0, 0.0], [1.0, 0.0]));
    s.app.shapes.insert(4, Shape::Point([2.0, 2.0]));
    s.app.dimensions.insert(10, (DType::Symmetric, 0.0));
    s.app.dimensions.insert(11, (DType::Distance, 1.5));
    let g: Vec<_> = (1..=4).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
    let symmetric = s
        .add_d3(AppPtr::from_addr(10), g[0], g[1], g[2])
        .expect("two points and an axis");
    s.add_d(AppPtr::from_addr(11), g[0], g[3]).expect("a distance");
    s.fix(g[2]);
    s.prepare_symmetric_for_resolve(symmetric, true);
    (s, g)
}

#[test]
fn a_fixed_node_and_a_node_with_no_plain_bond_have_no_configuration() {
    let (mut s, g) = star_system();
    assert!(s.identical_to_not_resolvable(g[2], None), "the axis is fixed");
    assert!(!s.identical_to_not_resolvable(g[0], None));
    assert_eq!(
        s.find_rigid_star_rearrangement_configuration(g[1]),
        None,
        "the point 2 has the star bond only"
    );
    assert_eq!(s.calculate_rigid_star_rearrangement_s_index(g[1]), 0.0);
    assert_eq!(s.rigid_star_rearrangement_resolve_level(g[1]), 0);
    assert_eq!(s.rigid_star_rearrangement_resolvable(g[1], None), 0, "no best code");
    s.globals.use_best_code = true;
    assert_eq!(s.rigid_star_rearrangement_resolvable(g[1], None), 0);
}

#[test]
fn the_other_end_of_the_plain_bond_needs_an_image_through_the_star() {
    let (mut s, g) = star_system();
    s.globals.use_best_code = true;
    // The point 4 is not on the axis and has no SYMMETRY bond: `symmetric_to` gives null.
    assert_eq!(s.find_rigid_star_rearrangement_configuration(g[0]), None);
    let mut alt = g[3];
    assert_eq!(s.rigid_star_rearrangement_resolvable(g[0], Some(&mut alt)), 0);
    assert_eq!(alt, g[3], "the alt changes only with a configuration");
}
