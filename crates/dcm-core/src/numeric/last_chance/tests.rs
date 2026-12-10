//! The tests of the last chance with the model of the oracle scenario `o4_not_consistent`: two fixed points a and
//! b, and a point c at a distance from each. The resolve makes the bonds of a and b passive, thus each d node points
//! to c. The expected stacks come from the measurement of the original (gdb on 0x676cf0: 1 member, 2 fixed
//! supports, 2 d nodes, and `wont_solve` gives 1).

use dcm_types::AppPtr;
use dcm_types::enums::DType;

use super::*;
use crate::model::view::ApplyState;
use crate::system::nodes::FixedState;
use crate::system::test_app::{Shape, TestApp};

/// The node status `FIXED` (1)
const FIXED: i32 = 1;

/// The v stack item of the d node `d`.
const fn vd(d: Id<DNode>) -> VRecord {
    VRecord::V(VNode::D(d))
}

/// The v stack item of the r node `r`.
const fn vr(r: Id<RNode>) -> VRecord {
    VRecord::V(VNode::R(r))
}

/// A system with the state 4.
fn system() -> System<TestApp> {
    let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
    s.globals.apply_state = ApplyState(4);
    s
}

/// Add a geometry node with the status `RESOLVED`.
fn add(s: &mut System<TestApp>, app: usize, shape: Shape) -> Id<GNode> {
    s.app.shapes.insert(app, shape);
    let g = s.add_g(AppPtr::from_addr(app)).expect("add_g gives a node");
    s.g_nodes[g].s_status = [RESOLVED; 3];
    g
}

/// Add a distance from `from` to `to`: the bond of `from` is passive, as after the resolve of `to`.
fn distance(s: &mut System<TestApp>, app: usize, from: Id<GNode>, to: Id<GNode>) -> Id<DNode> {
    s.app.dimensions.insert(app, (DType::Distance, 2.0));
    let d = s.add_d(AppPtr::from_addr(app), from, to).expect("add_d gives a node");
    let h = s.d_nodes[d].bonds[0];
    s.bonds[h].passive = true;
    d
}

/// Fix a node: the fixed state 0 and the status `FIXED`.
fn fix(s: &mut System<TestApp>, g: Id<GNode>) {
    s.g_nodes[g].fixed = FixedState::FIXED;
    s.g_nodes[g].s_status = [FIXED; 3];
}

/// The first collect of `lc` in the main partition, with the argument byte +25 (`build`) of the first `execute`.
fn collect(s: &mut System<TestApp>, lc: &mut LastChance) -> bool {
    s.lc_collect(s.main, lc, true, false, &mut LcReturn::default())
}

/// The model of `o4_not_consistent` with its nodes a, b, c and its d nodes a–c, b–c.
fn o4() -> (System<TestApp>, [Id<GNode>; 3], [Id<DNode>; 2]) {
    let mut s = system();
    let a = add(&mut s, 1, Shape::Point([0.0, 0.0]));
    let b = add(&mut s, 2, Shape::Point([3.0, 4.0]));
    let c = add(&mut s, 3, Shape::Point([1.0, 1.0]));
    fix(&mut s, a);
    fix(&mut s, b);
    let d1 = distance(&mut s, 10, a, c);
    let d2 = distance(&mut s, 11, b, c);
    s.app.take_log();
    (s, [a, b, c], [d1, d2])
}

#[test]
fn the_first_collect_of_o4_stacks_the_root_and_its_fixed_supports_and_stops() {
    let (mut s, [a, b, c], [d1, d2]) = o4();
    let mut lc = LastChance::new(c);
    assert!(!collect(&mut s, &mut lc));
    assert_eq!(lc.members, [c]);
    assert_eq!(lc.fixed.len(), 2);
    assert!(lc.fixed.contains(&a) && lc.fixed.contains(&b));
    assert_eq!(lc.dimensions.len(), 2);
    assert!(lc.dimensions.contains(&vd(d1)) && lc.dimensions.contains(&vd(d2)));
    assert_eq!((lc.collects, lc.stacked), (1, 1));
    assert!(lc.added && !lc.artificial_support);
    assert_eq!(lc.flagged_g.len(), 3);
    assert_eq!(lc.flagged_d.len(), 2);
}

/// A minimum d node of the supports writes 1 into the drag mode 0 (the dword at the pointer +88 of the argument).
#[test]
fn the_collect_of_a_minimum_d_node_writes_the_drag_mode_1() {
    let (mut s, [.., c], [d1, _]) = o4();
    s.minimum_d_nodes.insert(d1);
    let mut lc = LastChance::new(c);
    assert!(!collect(&mut s, &mut lc));
    assert_eq!(lc.drag_mode, 1);
    assert!(lc.dimensions.contains(&vd(d1)));
}

#[test]
fn execute_on_o4_gives_the_code_3_with_no_callback() {
    let (mut s, [.., c], _) = o4();
    let mut result = LcReturn {
        code: 0,
        ..LcReturn::default()
    };
    let p = s.main;
    s.last_chance_execute(p, c, [true, false, false, true], &mut result);
    assert_eq!(result.code, 3);
    assert_eq!((result.count, result.stop), (0, false));
    assert!(s.app.take_log().is_empty());
}

#[test]
fn the_return_starts_with_the_code_3() {
    assert_eq!(
        LcReturn::default(),
        LcReturn {
            count: 0,
            code: 3,
            stop: false
        }
    );
    let (_, [a, ..], _) = o4();
    let lc = LastChance::new(a);
    assert_eq!((lc.cost_limit, lc.cost, lc.drag_mode), (2_000_000, 0, 0));
    assert!(lc.first && !lc.repeat);
}

#[test]
fn the_direction_of_a_bond_follows_the_passive_states_and_the_fixed_ends() {
    let (mut s, [a, ..], [d1, _]) = o4();
    let [ha, hc] = s.d_nodes[d1].bonds;
    // One passive bond: the d node points to the active end.
    assert_eq!(s.d_towards_this(hc), 1);
    assert_eq!(s.d_towards_this(ha), -1);
    // Two active bonds: the d node points from the fixed end a to the free end c.
    s.bonds[ha].passive = false;
    assert_eq!(s.d_towards_this(hc), 1);
    assert_eq!(s.d_towards_this(ha), -1);
    // Two free ends: no direction.
    s.g_nodes[a].fixed = FixedState::FREE;
    assert_eq!(s.d_towards_this(hc), 0);
    // Two passive bonds: no direction.
    s.bonds[ha].passive = true;
    s.bonds[hc].passive = true;
    assert_eq!(s.d_towards_this(ha), 0);
}

#[test]
fn enter_lc_subdiag_rejects_a_fixed_or_not_consistent_root() {
    let (mut s, [a, _, c], _) = o4();
    let mut lc = LastChance::new(a);
    assert!(!s.enter_lc_subdiag(a, &mut lc, true));
    s.g_nodes[c].s_status = [6; 3];
    let mut lc = LastChance::new(c);
    assert!(!s.enter_lc_subdiag(c, &mut lc, true));
    assert!(lc.members.is_empty());
    // A flagged node gives `true` with no push.
    lc.flagged_g.push(c);
    assert!(s.enter_lc_subdiag(c, &mut lc, true));
    assert!(lc.members.is_empty());
}

/// An application set root (0x670e80) enters its members, and its first member becomes the seed. A set with no
/// member gives `false`, and the set itself never goes onto the members.
#[test]
fn an_application_set_root_enters_its_members() {
    let (mut s, [_, _, c], _) = o4();
    let e = add(&mut s, 5, Shape::Point([2.0, 2.0]));
    let unknown = s.partitions[s.main].unknown;
    let set = s.new_internal_set(unknown);
    let mut lc = LastChance::new(set);
    assert!(!s.enter_lc_subdiag(set, &mut lc, true));
    assert!(lc.members.is_empty());
    s.add_to_set(c, set);
    s.add_to_set(e, set);
    let members = s.set_members(set);
    let mut lc = LastChance::new(set);
    assert!(s.enter_lc_subdiag(set, &mut lc, true));
    assert_eq!(lc.members, members);
    assert_eq!(lc.sub.seed, members[0]);
}

#[test]
fn a_free_resolved_support_is_illegal_and_stops_the_collect() {
    let (mut s, [a, _, c], _) = o4();
    let e = add(&mut s, 5, Shape::Point([2.0, 2.0]));
    distance(&mut s, 12, e, c);
    let mut lc = LastChance::new(c);
    assert!(!collect(&mut s, &mut lc));
    assert!(!lc.members.contains(&e) && !lc.fixed.contains(&e));
    assert!(s.lc_illegal_support(e));
    // A fixed node is a legal support. A free node with the status 6 or 13 is illegal or legal by its status.
    assert!(!s.lc_illegal_support(a));
    s.g_nodes[e].s_status = [6; 3];
    assert!(s.lc_illegal_support(e));
    s.g_nodes[e].s_status = [13; 3];
    assert!(!s.lc_illegal_support(e));
}

#[test]
fn a_bond_that_points_away_from_the_root_adds_no_support() {
    // The shape of c8_over_defined: the point e is constructed from c, thus the d node c–e points to e. The
    // original gives 1 member and 2 fixed supports at `wont_solve` (measured with gdb on c8_over_defined).
    let (mut s, [a, b, c], _) = o4();
    let e = add(&mut s, 5, Shape::Point([2.0, 2.0]));
    let d = distance(&mut s, 12, c, e);
    assert_eq!(s.d_towards_this(s.d_nodes[d].bonds[0]), -1);
    let mut lc = LastChance::new(c);
    assert!(!collect(&mut s, &mut lc));
    assert_eq!(lc.members, [c]);
    assert_eq!(lc.fixed.len(), 2);
    assert!(lc.fixed.contains(&a) && lc.fixed.contains(&b));
    assert!(!lc.dimensions.contains(&vd(d)));
}

/// A symmetric pair root (0x670b30) enters the node of each support, and the node of the first support becomes the
/// seed. With no support, the result is `true` and nothing enters.
#[test]
fn a_symmetric_pair_root_enters_the_nodes_of_its_supports() {
    let (mut s, [a, _, c], [d1, _]) = o4();
    let pair = crate::system::symmetric_pair::SymmetricPairData {
        supports: Vec::new(),
        star: a,
        equal_radius: None,
        between: false,
        line_three: false,
    };
    let root = add(&mut s, 9, Shape::Point([5.0, 5.0]));
    s.g_nodes[root].symmetric_pair = Some(Box::new(pair.clone()));
    let mut lc = LastChance::new(root);
    assert!(s.enter_lc_subdiag(root, &mut lc, true));
    assert!(lc.members.is_empty());
    let on_c = s.d_nodes[d1]
        .bonds
        .into_iter()
        .find(|&h| s.bonds[h].g_node == c)
        .unwrap();
    s.g_nodes[root].symmetric_pair = Some(Box::new(crate::system::symmetric_pair::SymmetricPairData {
        supports: vec![on_c],
        ..pair
    }));
    let mut lc = LastChance::new(root);
    assert!(s.enter_lc_subdiag(root, &mut lc, true));
    assert_eq!((lc.members, lc.sub.seed), (vec![c], c));
}

/// A dragged root whose bonds come from the fixed nodes a and b (`d_towards_this` gives 1) is not being dragged
/// (0x673a95), thus it enters the subdiagram.
#[test]
fn a_dragged_root_with_a_bond_towards_it_is_not_being_dragged() {
    let (mut s, [.., c], _) = o4();
    s.g_nodes[c].drag = Some(crate::system::drag_plan::DragData {
        kind: 0,
        status: 1,
        position: d3u::geom::Vec2::new(0.0, 0.0),
        ..crate::system::drag_plan::DragData::NEW
    });
    assert!(!s.lc_being_dragged(c));
    let mut lc = LastChance::new(c);
    assert!(s.enter_lc_subdiag(c, &mut lc, true));
    assert_eq!(lc.members, [c]);
}

#[test]
fn wont_solve_gives_true_for_one_point() {
    let (s, [.., c], _) = o4();
    let mut lc = LastChance::new(c);
    lc.members.push(c);
    assert!(s.lc_wont_solve(&lc));
}

/// Two points give `true`, and a seed that is not the root gives `false`. Three nodes with a DISTANCE from the top
/// member to the other node give `true`, and three nodes with no such bond give `false`.
#[test]
fn wont_solve_of_more_members() {
    let (s, [a, b, c], _) = o4();
    let mut lc = LastChance::new(c);
    lc.members.extend([a, c]);
    assert!(s.lc_wont_solve(&lc), "two points");
    lc.sub.seed = a;
    assert!(!s.lc_wont_solve(&lc), "a seed that is not the root");
    lc.sub.seed = c;
    lc.fixed.push(b);
    assert!(s.lc_wont_solve(&lc), "the DISTANCE from c to b");
    let mut lc = LastChance::new(c);
    lc.members.extend([b, a, c]);
    assert!(s.lc_wont_solve(&lc), "the item 1 is a: the DISTANCE from c to a");
    let mut lc = LastChance::new(b);
    lc.members.extend([c, a, b]);
    assert!(!s.lc_wont_solve(&lc), "no bond from b to a");
    lc.members.push(c);
    assert!(!s.lc_wont_solve(&lc), "four members");
}

#[test]
fn the_slots_of_the_classes_that_the_port_does_not_make_give_false() {
    let (s, [a, ..], [d1, _]) = o4();
    assert!(!s.d_directed(d1));
    assert!(!s.lc_split_marker(a));
    assert!(!s.lc_ladder_resolved_set(a), "a plain node has the base slot 122");
    assert!(!s.lc_a_resolved_set(a));
    assert!(s.lc_fixed(a));
}

/// Bit 23 of +488 (the byte +490 is negative) gives `false` (0x673a11 jumps to `xor r12d, r12d`).
#[test]
fn a_circle_with_a_radius_drag_is_not_being_dragged() {
    let mut s = system();
    let c = add(&mut s, 7, Shape::Circle([0.0, 0.0], 2.0));
    // No drag data: the drag status 0.
    assert!(!s.lc_being_dragged(c));
    s.init_drag(c, 2);
    s.apply_drag(c, 2);
    assert_eq!(s.g_nodes[c].flags & 0x80_0000, 0x80_0000);
    assert!(!s.lc_being_dragged(c));
}

/// A dragged node with no partner, no bit 23, and no bond is being dragged.
#[test]
fn a_dragged_node_with_no_bond_is_being_dragged() {
    let mut s = system();
    let c = add(&mut s, 7, Shape::Circle([0.0, 0.0], 2.0));
    s.init_drag(c, 2);
    s.set_drag_status(c, 3);
    assert_eq!(s.g_nodes[c].flags & 0x80_0000, 0);
    assert!(s.lc_being_dragged(c));
}

/// The square of the split-off tests after its two-point split, with each geometry node and each child in the
/// resolved list, as in step 633 of `x2_comsol_polygon`. The marker is at the head of the resolved list.
fn split_square_in_resolved() -> (System<TestApp>, Id<GNode>) {
    use crate::system::split::SplitKind;
    use crate::system::split_off::tests::{split_square, square};

    let (mut s, p) = square();
    let (_, marker) = split_square(&mut s, p, SplitKind::WithAngles);
    let resolved = s.partitions[s.main].resolved;
    let nodes: Vec<Id<GNode>> = s.g_nodes.iter().map(|(g, _)| g).collect();
    for g in nodes {
        if g != marker && !s.is_split_marker(g) {
            crate::model::list::move_to_list(&mut s.g_nodes, &mut s.g_lists, g, Some(resolved), None);
        }
    }
    (s, marker)
}

#[test]
fn add_internal_bonds_skips_the_renormalised_d_nodes_and_the_two_point_marker_of_a_split() {
    let (s, marker) = split_square_in_resolved();
    let m = s.split_nodes.markers[&marker];
    // Slot 82 is true for the split d node, and its ends are of the types that the walk reads.
    assert!(s.d_directed(m.split));
    assert!(s.lc_split_marker(marker));
    let resolved = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[s.main].resolved);
    assert!(resolved.contains(&marker) && resolved.contains(&m.a) && resolved.contains(&m.b));
    assert_eq!(s.lc_original_set(m.a), None);
    s.lc_add_internal_bonds(s.main);
}

#[test]
fn add_internal_bonds_skips_the_one_point_marker_of_a_bowtie() {
    use crate::system::split_one_point::tests::{bowtie, bowtie_split};

    let (mut s, p) = bowtie();
    let mut split = bowtie_split(&mut s, p);
    s.split_off_components(&mut split, &mut crate::system::split::SplitFlags::default());
    let marker = *s
        .split_nodes
        .one_point_markers
        .keys()
        .next()
        .expect("a one-point marker");
    assert!(s.lc_split_marker(marker));
    let resolved = s.partitions[s.main].resolved;
    assert!(nodes_of(&s.g_nodes, &s.g_lists, resolved).contains(&marker));
    s.lc_add_internal_bonds(s.main);
}

/// `DCM2_two_point_marker::enter_lc_subdiag` (0x6711c0) is slot 221 of its split child (slot 373).
#[test]
fn a_two_point_marker_root_enters_its_split_child() {
    let (mut s, marker) = split_square_in_resolved();
    let m = &s.split_nodes.markers[&marker];
    let child = if m.split_a { m.a } else { m.b };
    let mut by_marker = LastChance::new(marker);
    let entered = s.enter_lc_subdiag(marker, &mut by_marker, true);
    let mut by_child = LastChance::new(marker);
    let expected = s.enter_lc_subdiag(child, &mut by_child, true);
    assert_eq!(
        (entered, by_marker.members, by_marker.sub.seed),
        (expected, by_child.members, by_child.sub.seed)
    );
}

/// The model o4 with a resolved set r whose supports are the bonds of c to a and to b, as the set root of step 633
/// of `x2_comsol_polygon`.
fn o4_with_a_set_root() -> (System<TestApp>, Id<GNode>, Id<GNode>) {
    use crate::system::sets::resolved::SetData;

    let (mut s, [.., c], [d1, d2]) = o4();
    let r = add(&mut s, 9, Shape::Point([0.0, 0.0]));
    let supports = [d1, d2].map(|d| s.d_nodes[d].bonds[1]).to_vec();
    assert!(supports.iter().all(|&h| s.bonds[h].g_node == c));
    s.g_nodes[r].set = Some(Box::new(SetData {
        supports,
        set_type: 1,
        kind: 0,
        variable: None,
        equal_distances: false,
        kind_2: false,
    }));
    (s, r, c)
}

#[test]
fn a_resolved_set_root_enters_the_nodes_of_its_supports_and_gives_the_seed() {
    let (mut s, r, c) = o4_with_a_set_root();
    let mut lc = LastChance::new(r);
    assert_eq!(lc.sub.seed, r);
    assert!(!lc.sub.single);
    assert!(s.enter_lc_subdiag(r, &mut lc, true));
    // The second support has the same node, which has the flag: no second push.
    assert_eq!(lc.members, [c]);
    assert_eq!(lc.sub.seed, c);
    assert!(s.lc_a_resolved_set(r) && !s.lc_a_resolved_set(c));
}

/// The collect of a resolved set root does not ask `wont_solve`. Each d node of c points to c from a fixed node,
/// thus `add_dependants` adds nothing and does not set +21769. `add_fixed_supports` then gives the supports of c:
/// its two d nodes go onto the v stack, and the fixed ends a and b go onto the fixed stack.
#[test]
fn the_collect_of_a_resolved_set_root_does_not_ask_wont_solve() {
    let (mut s, r, c) = o4_with_a_set_root();
    let mut lc = LastChance::new(r);
    assert!(s.enter_lc_subdiag(r, &mut lc, true));
    let mut stacks = LcStacks::copy_of(&lc);
    let mut flags = LcFlags::of(&stacks);
    assert!(s.lc_add_dependants(s.main, &mut lc, &mut stacks, &mut flags));
    assert!(!lc.flag_21769);
    let before = stacks.clone();
    assert!(s.lc_add_fixed_supports(s.main, &mut lc, &mut stacks, &mut flags));
    assert_eq!(stacks.g, [c]);
    let bonds = crate::model::list::nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[c].bonds);
    assert!(!bonds.is_empty());
    // The fixed ends a and b of the bonds of c, in the sequence of the bonds.
    let ends: Vec<Id<GNode>> = bonds
        .iter()
        .map(|&h| s.bonds[s.bonds[h].pair.expect("the other bond")].g_node)
        .collect();
    assert_eq!(stacks.fixed[before.fixed.len()..], ends[..]);
    assert!(bonds.iter().all(|&h| flags.a_d.contains(&s.bonds[h].d_node)));
    assert_eq!(stacks.v.len(), before.v.len() + bonds.len());
}

#[test]
fn add_dependants_does_not_follow_a_d_node_that_points_to_the_member() {
    let (mut s, r, c) = o4_with_a_set_root();
    let mut lc = LastChance::new(r);
    assert!(s.enter_lc_subdiag(r, &mut lc, true));
    let mut stacks = LcStacks::copy_of(&lc);
    let mut flags = LcFlags::of(&stacks);
    assert!(s.lc_add_dependants(s.main, &mut lc, &mut stacks, &mut flags));
    assert_eq!(stacks.g, [c]);
    assert!(stacks.v.is_empty() && stacks.d.is_empty() && stacks.fixed.is_empty());
    assert!(!lc.flag_21768 && !lc.flag_21769);
    // `g_hit` gave c the flag B.
    assert!(flags.b_g.contains(&c));
}

/// The point e depends on c: the bond of c is passive, thus the d node c–e points to e. An under-defined e (status
/// 13) is a dependant: `d_hit` pushes the d node, and `g_hit` pushes e. A resolved e is not a dependant.
#[test]
fn add_dependants_pushes_an_under_defined_dependant_and_its_d_node() {
    let (mut s, [.., c], _) = o4();
    let e = add(&mut s, 5, Shape::Point([2.0, 2.0]));
    let d = distance(&mut s, 12, c, e);
    let run = |s: &System<TestApp>| {
        let mut lc = LastChance::new(c);
        lc.members.push(c);
        let mut stacks = LcStacks::copy_of(&lc);
        let mut flags = LcFlags::of(&stacks);
        assert!(s.lc_add_dependants(s.main, &mut lc, &mut stacks, &mut flags));
        stacks
    };
    let resolved = run(&s);
    assert_eq!(resolved.g, [c]);
    assert!(resolved.v.is_empty());
    s.g_nodes[e].s_status = [13; 3];
    let under = run(&s);
    assert_eq!(under.g, [c, e]);
    assert_eq!(under.v, [vd(d)]);
    assert!(under.fixed.is_empty() && under.d.is_empty());
}

/// `DCM2_equal_size::enter_lc_subdiag` (0x670ef0) of an equal size with no hes node gives `false`.
#[test]
fn an_equal_size_root_with_no_hes_node_does_not_enter() {
    let (mut s, ..) = o4();
    let p = s.main;
    let e = s.new_equal_dist(p, 1);
    let mut lc = LastChance::new(e);
    assert!(!s.enter_lc_subdiag(e, &mut lc, true));
    assert!(lc.members.is_empty());
}

/// The walk of `DCM2_equal_size::enter_lc_subdiag` (0x670ef0): the hes node a–c has no free end (a is fixed, c has
/// the status 13), thus slot 221 of a gives `false` and slot 221 of c puts c onto the members as the seed. The bonds
/// of a–c have different passive states, thus the equal size has no defining hes node.
#[test]
fn an_equal_size_root_enters_the_end_of_a_hes_node_with_no_free_end() {
    let (mut s, [_, _, c], [d1, _]) = o4();
    let p = s.main;
    let e = s.new_equal_dist(p, 1);
    s.g_nodes[e]
        .equal_size
        .as_mut()
        .expect("an equal size has its data")
        .hes = vec![d1];
    assert_eq!(s.equal_size_defining(e), None);
    let mut lc = LastChance::new(e);
    // With the status 11, c is free, and the walk gives `false`.
    assert!(!s.enter_lc_subdiag(e, &mut lc, true));
    s.g_nodes[c].s_status = [13; 3];
    assert!(s.enter_lc_subdiag(e, &mut lc, true));
    assert_eq!(lc.members, [c]);
    assert_eq!(lc.sub.seed, c);
}

/// An equal size has the base slot 220: the part 0x673dc0 puts it onto the members (slot 267 gives the node).
#[test]
fn an_equal_size_support_goes_onto_the_members() {
    let (mut s, [.., c], _) = o4();
    let p = s.main;
    let e = s.new_equal_dist(p, 1);
    // A free node with the status 11 is an illegal support: the status 13 is not.
    s.g_nodes[e].s_status = [13; 3];
    let mut lc = LastChance::new(c);
    assert!(s.lc_g_stack_as_support(p, e, &mut lc));
    assert_eq!(lc.members, [e]);
    assert!(lc.fixed.is_empty() && lc.added);
}

/// A split child of c with the status 6 (not consistent) makes `child_hit` set the byte +144, thus `add_dependants`
/// gives `false` (the code 3 of `execute`).
#[test]
fn a_walk_to_a_not_consistent_child_stops() {
    let (mut s, [.., c], _) = o4();
    let e = add(&mut s, 5, Shape::Point([2.0, 2.0]));
    s.g_nodes[e].s_status = [6; 3];
    s.split_nodes.children.insert(c, vec![e]);
    s.split_nodes.parent.insert(e, c);
    let mut lc = LastChance::new(c);
    lc.members.push(c);
    let mut stacks = LcStacks::copy_of(&lc);
    let mut flags = LcFlags::of(&stacks);
    assert!(!s.lc_add_dependants(s.main, &mut lc, &mut stacks, &mut flags));
    assert!(!lc.flag_21768, "a failed walk sets no byte of the subdiagram");
}

#[test]
fn constrain_circle_radii_of_points_gives_false() {
    let (mut s, [a, b, c], _) = o4();
    let mut stacks = LcStacks {
        g: vec![a, b, c],
        ..LcStacks::default()
    };
    let mut lc = LastChance::new(a);
    assert!(!s.lc_constrain_circle_radii(&mut lc, &mut stacks));
    assert!(lc.radius.is_none());
}

/// One free circle with no radius is the candidate: a new internal RADIUS r node with the radius of the circle goes
/// onto the v stack, and `erase_radius_garbage` deletes it.
#[test]
fn constrain_circle_radii_of_a_free_circle_adds_a_radius() {
    let mut s = system();
    let c = add(&mut s, 7, Shape::Circle([0.0, 0.0], 2.0));
    let mut stacks = LcStacks {
        g: vec![c],
        ..LcStacks::default()
    };
    let mut lc = LastChance::new(c);
    assert!(s.lc_constrain_circle_radii(&mut lc, &mut stacks));
    let r = lc.radius.expect("the new r node is at +3672");
    assert_eq!(stacks.v, [VRecord::V(VNode::R(r))]);
    assert_eq!(s.r_nodes[r].kind, ConstraintKind::RADIUS);
    assert!(s.r_nodes[r].app.is_null());
    s.lc_erase_radius_garbage(&mut lc);
    assert!(lc.radius.is_none());
    assert!(!s.r_nodes.contains(r));
}

/// A circle with a radius, a fixed circle, and two free circles give no candidate, or two, thus `false`.
#[test]
fn constrain_circle_radii_without_one_candidate_gives_false() {
    let (mut s, c, _) = circle_with_radius();
    let one = |s: &mut System<TestApp>, g: Vec<Id<GNode>>| {
        let mut lc = LastChance::new(g[0]);
        s.lc_constrain_circle_radii(
            &mut lc,
            &mut LcStacks {
                g,
                ..LcStacks::default()
            },
        )
    };
    assert!(!one(&mut s, vec![c]));
    let fixed = add(&mut s, 20, Shape::Circle([5.0, 0.0], 1.0));
    fix(&mut s, fixed);
    assert!(!one(&mut s, vec![c, fixed]));
    let free = [21, 22].map(|app| add(&mut s, app, Shape::Circle([0.0, 5.0], 1.0)));
    assert!(!one(&mut s, free.to_vec()));
}

/// The r node of a circle in the radius list of its partition (`system(false)` gives `false`) fixes the radius. An
/// EQUAL_RADIUS to such a circle fixes the radius of the other circle only with `equal`.
#[test]
fn effectively_fixed_radius_reads_the_radius_and_the_equal_radius() {
    let (mut s, c, r) = circle_with_radius();
    assert!(!s.r_system(r));
    assert!(s.effectively_fixed_radius(c, false));
    let other = add(&mut s, 30, Shape::Circle([5.0, 0.0], 2.0));
    assert!(!s.effectively_fixed_radius(other, true));
    s.app.dimensions.insert(31, (DType::EqualRadius, 0.0));
    let d = s.add_d(AppPtr::from_addr(31), c, other).expect("add_d gives a node");
    assert_eq!(s.d_nodes[d].kind, ConstraintKind::EQUAL_RADIUS);
    assert!(s.effectively_fixed_radius(other, true));
    assert!(!s.effectively_fixed_radius(other, false));
}

/// A circle with a radius: the system, the circle, and its r node.
fn circle_with_radius() -> (System<TestApp>, Id<GNode>, Id<RNode>) {
    let mut s = system();
    let c = add(&mut s, 7, Shape::Circle([0.0, 0.0], 2.0));
    s.app.dimensions.insert(8, (DType::Radius, 2.0));
    let r = s.add_r(AppPtr::from_addr(8), c).expect("add_r gives a node");
    s.app.take_log();
    (s, c, r)
}

/// The active radius bond of a member puts its r node onto the stack of the v nodes (+5800) with the flag, one time.
#[test]
fn the_radius_bond_of_a_member_stacks_its_r_node() {
    let (s, c, r) = circle_with_radius();
    assert_eq!(s.g_nodes[c].radius_bond_counts.0[0], 1);
    let mut lc = LastChance::new(c);
    assert!(s.lc_stack_immediate_supports(s.main, c, &mut lc));
    assert_eq!(lc.dimensions, [vr(r)]);
    assert!(lc.added && lc.flagged_r == [r] && lc.renormalised.is_empty());
    assert!(s.lc_stack_immediate_supports(s.main, c, &mut lc));
    assert_eq!(lc.dimensions, [vr(r)]);
}

/// The variable of an r node (`DCM_add_vr`) has the active cf node of its r node. Its supports are the r node (on the
/// stack of the v nodes, one time) and the circle of the radius bond (slot 220): a fixed circle goes onto the stack of
/// the fixed supports.
#[test]
fn the_variable_of_an_r_node_stacks_its_r_node_and_its_circle() {
    let (mut s, c, r) = circle_with_radius();
    let v = s.add_vr(AppPtr::from_addr(9), r);
    fix(&mut s, c);
    let cf = LcCf {
        owner: Cf::Radius(r),
        passive: false,
        term: None,
    };
    assert_eq!(s.lc_cf_list(v), [cf]);
    let mut lc = LastChance::new(v);
    assert!(s.lc_stack_immediate_supports(s.main, v, &mut lc));
    assert_eq!(lc.dimensions, [vr(r)]);
    assert!(lc.added && lc.flagged_r == [r]);
    assert!(lc.g_flagged(c) && lc.fixed == [c]);
    // The circle stacks the r node of its radius bond again only if the r node has no flag.
    assert!(s.lc_stack_immediate_supports(s.main, c, &mut lc));
    assert_eq!(lc.dimensions, [vr(r)]);
}

/// With the byte +147 (the byte +21769 of the subdiagram), `r_hit` puts the r node onto the v stack with the flag A.
/// Without the byte, the v stack stays empty.
#[test]
fn r_hit_with_the_byte_147_pushes_the_r_node_onto_the_v_stack() {
    let (s, c, r) = circle_with_radius();
    for towards in [false, true] {
        let mut lc = LastChance::new(c);
        lc.members.push(c);
        lc.flagged_g.push(c);
        lc.flag_21769 = towards;
        let mut stacks = LcStacks::copy_of(&lc);
        let mut flags = LcFlags::of(&stacks);
        assert!(s.lc_add_dependants(s.main, &mut lc, &mut stacks, &mut flags));
        let expected: &[VRecord] = if towards { &[vr(r)] } else { &[] };
        assert_eq!(stacks.v, expected);
        assert_eq!(flags.a_v(vr(r)), towards);
        // `build` and `process` keep the r node of the member.
        let built = s.lc_build(&mut lc, &stacks);
        assert_eq!(built.v, expected);
        assert_eq!(s.lc_process(&built, &flags).v, expected);
    }
}

#[test]
fn the_copies_of_the_stacks_have_the_reverse_order_and_the_flag_a() {
    let (s, [a, b, c], [d1, d2]) = o4();
    let mut lc = LastChance::new(c);
    lc.members.extend([a, c]);
    lc.fixed.push(b);
    lc.dimensions.extend([vd(d1), vd(d2)]);
    let stacks = LcStacks::copy_of(&lc);
    assert_eq!(stacks.g, [c, a]);
    assert_eq!(stacks.v, [vd(d2), vd(d1)]);
    assert_eq!(stacks.fixed, [b]);
    let flags = LcFlags::of(&stacks);
    assert!([a, b, c].iter().all(|g| flags.a_g.contains(g)));
    assert!(flags.a_d.contains(&d1) && flags.a_d.contains(&d2) && flags.b_g.is_empty());
    let _ = s;
}

#[test]
#[should_panic(expected = "DCM2_resolved_set::enter_lc_subdiag of a set with no support (0x670c70)")]
fn a_resolved_set_root_with_no_support_stops() {
    let (mut s, r, _) = o4_with_a_set_root();
    s.g_nodes[r].set.as_mut().expect("a set").supports.clear();
    let mut lc = LastChance::new(r);
    let _ = s.enter_lc_subdiag(r, &mut lc, true);
}

#[test]
fn a_renormalised_d_node_goes_onto_its_own_stack() {
    let (s, marker) = split_square_in_resolved();
    let d = s.split_nodes.markers[&marker].split;
    let mut lc = LastChance::new(marker);
    assert!(s.lc_d_stack_as_support(s.main, d, &mut lc));
    assert_eq!(lc.renormalised, [d]);
    assert!(lc.dimensions.is_empty() && lc.added && lc.flagged_d == [d]);
    // A second visit finds the flag and pushes nothing.
    assert!(s.lc_d_stack_as_support(s.main, d, &mut lc));
    assert_eq!(lc.renormalised, [d]);
}

#[test]
fn a_dragged_split_child_is_not_being_dragged() {
    let (mut s, marker) = split_square_in_resolved();
    let child = s.split_nodes.markers[&marker].a;
    assert!(s.split_parent(child).is_some());
    s.init_drag(child, 2);
    s.set_drag_status(child, 3);
    assert!(!s.lc_being_dragged(child));
}

/// The model of `o4` with a point e and a distance between c and e. With `towards_c`, the bond of e is passive, thus
/// the d node points to c. Else the bond of c is passive, and the d node points to e. Return the system, the nodes
/// a, b, c, e, and the d nodes a–c, b–c, and the distance of e.
fn o4_with_e(towards_c: bool) -> (System<TestApp>, [Id<GNode>; 4], [Id<DNode>; 3]) {
    let (mut s, [a, b, c], [d1, d2]) = o4();
    let e = add(&mut s, 4, Shape::Point([2.0, 0.0]));
    let d3 = if towards_c {
        distance(&mut s, 12, e, c)
    } else {
        distance(&mut s, 12, c, e)
    };
    s.app.take_log();
    (s, [a, b, c, e], [d1, d2, d3])
}

/// The stacks of `collect` for [`o4_with_e`] (the last item is the top), and a last chance with the member c (the
/// flag A).
fn o4_stacks(nodes: [Id<GNode>; 4], d: [Id<DNode>; 3]) -> (LastChance, LcStacks) {
    let [a, b, c, e] = nodes;
    let mut lc = LastChance::new(c);
    lc.flagged_g.push(c);
    let stacks = LcStacks {
        g: vec![c, e],
        v: d.map(vd).to_vec(),
        d: Vec::new(),
        fixed: vec![a, b],
    };
    (lc, stacks)
}

#[test]
fn build_gives_the_reversed_copies_when_each_node_has_a_dependency() {
    let (s, nodes @ [a, b, c, e], d @ [d1, d2, d3]) = o4_with_e(true);
    let (mut lc, stacks) = o4_stacks(nodes, d);
    let out = s.lc_build(&mut lc, &stacks);
    // The query walk from e finds the member c through the d node that points to c.
    assert_eq!(out.g, [e, c]);
    assert_eq!(out.v, [d3, d2, d1].map(vd));
    assert!(out.d.is_empty());
    assert_eq!(out.fixed, [b, a]);
    assert!(lc.sub_dependants.is_empty());
}

/// The node e with no dependency goes onto the stack of the sub-dependants, and its d node does not go onto the new
/// v stack.
#[test]
fn build_puts_a_node_with_no_dependency_onto_the_sub_dependants() {
    // The d node points away from c, thus d_hit gives 0 before the test of the flag F, and the walk finds nothing.
    let (s, nodes @ [a, b, c, e], d @ [d1, d2, _]) = o4_with_e(false);
    let (mut lc, stacks) = o4_stacks(nodes, d);
    let out = s.lc_build(&mut lc, &stacks);
    assert_eq!(lc.sub_dependants, [e]);
    assert_eq!(out.g, [c]);
    assert_eq!(out.v, [d2, d1].map(vd));
    assert_eq!(out.fixed, [b, a]);
}

#[test]
fn the_query_walk_finds_a_node_with_the_flag_f_and_not_a_node_without_it() {
    let (s, [_, _, c, e], _) = o4_with_e(true);
    let none = std::collections::BTreeSet::new();
    assert!(s.lc_query(e, &std::collections::BTreeSet::from([c]), &none));
    assert!(!s.lc_query(e, &std::collections::BTreeSet::new(), &none));
}

#[test]
fn process_gives_the_reversed_copies_of_the_stacks_of_build() {
    let (s, nodes @ [a, b, c, e], d @ [d1, d2, d3]) = o4_with_e(true);
    let (_, stacks) = o4_stacks(nodes, d);
    let records = s.lc_process(&stacks, &LcFlags::of(&stacks));
    assert_eq!(records.g, [e, c]);
    assert_eq!(records.v, [d3, d2, d1].map(vd));
    assert_eq!(records.fixed, [b, a]);
}

#[test]
fn process_keeps_a_defining_renormalised_d_node_off_the_v_stack() {
    let (mut s, stacks, other) = renormalised_on_the_d_stack();
    set_renormalised(&mut s, &stacks, other, true);
    assert!(s.lc_process(&stacks, &LcFlags::default()).v.is_empty());
    // A partner with the flag (on the d stack) also keeps the d node off the v stack.
    let d = stacks.d[0];
    set_renormalised(&mut s, &stacks, d, false);
    assert!(s.lc_process(&stacks, &LcFlags::default()).v.is_empty());
}

/// A renormalised d node that is not defining, whose partner is not on the d stack, goes onto the v stack (0x67acf0).
#[test]
fn process_puts_a_renormalised_d_node_with_no_partner_on_the_d_stack_onto_the_v_stack() {
    let (mut s, stacks, other) = renormalised_on_the_d_stack();
    set_renormalised(&mut s, &stacks, other, false);
    assert_eq!(s.lc_process(&stacks, &LcFlags::default()).v, [vd(stacks.d[0])]);
}

/// The split square with its renormalised d node on the d stack, and a second d node of the system.
fn renormalised_on_the_d_stack() -> (System<TestApp>, LcStacks, Id<DNode>) {
    let (s, marker) = split_square_in_resolved();
    let d = s.split_nodes.markers[&marker].split;
    let other = s
        .d_nodes
        .iter()
        .map(|(x, _)| x)
        .find(|&x| x != d)
        .expect("a second d node");
    let stacks = LcStacks {
        d: vec![d],
        ..LcStacks::default()
    };
    (s, stacks, other)
}

/// The record `i` of each array is the item `i` from the top of the related stack of `process`.
#[test]
fn the_arrays_of_the_subdiagram_get_the_items_from_the_top_of_the_stacks() {
    let (_, [a, b, c], [d1, d2]) = o4();
    let mut lc = LastChance::new(c);
    let records = LcRecords {
        g: vec![a, c],
        v: vec![vd(d1), vd(d2)],
        fixed: vec![b],
    };
    System::<TestApp>::lc_initialise_arrays(&mut lc, &records);
    let g: Vec<Id<GNode>> = lc.sub.g.iter().map(|r| r.node).collect();
    let v: Vec<VNode> = lc.sub.v.iter().map(|r| r.node).collect();
    assert_eq!(g, [c, a]);
    assert_eq!(v, [VNode::D(d2), VNode::D(d1)]);
    assert_eq!(lc.sub.fixed, [NumericG::new(b)]);
    assert!(lc.sub.v.iter().all(|r| r.statuses == [NumericV::NEW_ROW]));
}

/// An identity d node between two members makes one member of the count.
#[test]
fn the_count_of_execute_counts_the_identical_members_one_time() {
    let (mut s, [a, b, c], [d1, _]) = o4();
    let mut lc = LastChance::new(c);
    lc.sub.g = [c, a, b].map(NumericG::new).to_vec();
    assert_eq!(s.lc_identical_members(&lc), 3);
    // The bond of c is active, thus the walk from c goes to a.
    s.d_nodes[d1].flags |= D_IDENTITY;
    assert_eq!(s.lc_identical_members(&lc), 2);
    // The record of a is first: with no active bond of a, the record of c counts again.
    lc.sub.g = [a, c, b].map(NumericG::new).to_vec();
    s.g_nodes[a].bond_counts.0[0] = 0;
    assert!(s.active_bonds(a).is_empty());
    assert_eq!(s.lc_identical_members(&lc), 3);
}

/// The two-point marker of a resolved split has the status 11 and is not the root: `flag_extra` gives `true` and
/// pushes nothing.
#[test]
fn flag_extra_skips_a_resolved_split_marker() {
    let (mut s, marker) = split_square_in_resolved();
    let resolved = s.partitions[s.main].resolved;
    crate::model::list::move_to_list(&mut s.g_nodes, &mut s.g_lists, marker, Some(resolved), None);
    s.g_nodes[marker].s_status = [RESOLVED; 3];
    let root = s.split_nodes.markers[&marker].a;
    let mut lc = LastChance::new(root);
    assert!(s.lc_flag_extra(s.main, &mut lc, &LcFlags::default()));
    assert!(lc.extra.is_empty());
}

/// A split marker that is the root goes to the branch of the child and the parent. With no flag A on the two, the
/// marker does not go onto the stack. With the flag A on the child only, it goes onto the stack.
#[test]
fn flag_extra_of_a_split_marker_that_is_the_root() {
    let (mut s, marker) = split_square_in_resolved();
    let resolved = s.partitions[s.main].resolved;
    crate::model::list::move_to_list(&mut s.g_nodes, &mut s.g_lists, marker, Some(resolved), None);
    s.g_nodes[marker].s_status = [RESOLVED; 3];
    let mut lc = LastChance::new(marker);
    assert!(s.lc_flag_extra(s.main, &mut lc, &LcFlags::default()));
    assert!(lc.extra.is_empty());
    let m = s.split_nodes.markers[&marker];
    let child = if m.split_a { m.a } else { m.b };
    let mut flags = LcFlags::default();
    flags.a_g.insert(child);
    assert!(s.lc_flag_extra(s.main, &mut lc, &flags));
    assert_eq!(lc.extra, [marker]);
}

/// `activate_passive` reads the v stack from the top and makes each passive bond active. `passify_active` makes the
/// same bonds passive again.
#[test]
fn activate_passive_and_passify_active_change_the_same_bonds() {
    let (mut s, [.., c], [d1, d2]) = o4();
    let mut lc = LastChance::new(c);
    lc.v_stack = vec![vd(d1), vd(d2)];
    let codes = s.lc_activate_passive(&lc);
    // The first bond of each d node is passive, and the second one is active: the code 3.
    assert_eq!(codes.v, [(d2, 3), (d1, 3)]);
    let [h1, h2] = [d1, d2].map(|d| s.d_nodes[d].bonds[0]);
    assert!(!s.bonds[h1].passive && !s.bonds[h2].passive);
    s.lc_passify_active(&codes);
    assert!(s.bonds[h1].passive && s.bonds[h2].passive);
    let other = s.d_nodes[d1].bonds[1];
    assert!(!s.bonds[other].passive);
}

/// The subdiagram of the last chance has the slots of the last chance: slot 6 (`lc_modify_transforms`) runs. The
/// subdiagram has one member, thus the limited-dof pass applies. `limit_dofs` of a member that is not an alias
/// parametric gives `false`, thus the pass solves with the configuration of the pass 4. The step of that solve does
/// not improve the residual: the undo, `change_conditions_and_try_again_if_possible`, and the strict test give the
/// status 0. The later passes fail, the last chance gets no homotopy, and the result 0 of `compute` gives 1, because
/// the solving mode 1 is not a localised mode. In the mode 4, the loop of the removed components finds no component
/// that the solve fixed, thus the result is also 1.
#[test]
fn the_compute_of_a_last_chance_subdiagram_runs_slot_6() {
    for mode in [1, 4] {
        assert_eq!(compute_o4_in_the_mode(mode), 1, "the mode {mode}");
    }
}

/// The compute of the last chance of `o4_not_consistent` in the solving mode `mode`. The result is the result of
/// `compute` (0x678490).
fn compute_o4_in_the_mode(mode: i32) -> i32 {
    let (mut s, [a, b, c], [d1, d2]) = o4();
    let mut lc = LastChance::new(c);
    assert!(lc.sub.last_chance && !lc.sub.single);
    System::<TestApp>::lc_initialise_arrays(
        &mut lc,
        &LcRecords {
            g: vec![c],
            v: vec![vd(d1), vd(d2)],
            fixed: vec![a, b],
        },
    );
    s.estimate_size(&mut lc.sub);
    let p = s.main;
    s.partitions[p].mode = mode;
    s.lc_compute(p, &mut lc, true, false, false)
}

/// `apply_move_transforms` (0x701400) does nothing with a last command other than 4 and 7.
#[test]
fn apply_move_transforms_acts_only_in_a_move_and_evaluate() {
    let (mut s, [.., c], _) = o4();
    let p = s.main;
    s.partitions[p].last_command = 1;
    assert!(!s.lc_apply_move_transforms(p, &[c]));
    assert!(!s.partitions[p].move_transforms_applied);
    s.partitions[p].last_command = 4;
    assert!(s.lc_apply_move_transforms(p, &[c]));
    assert!(s.partitions[p].move_transforms_applied);
}

/// `build_empty` (0x673120) gives the reversed copy of each of the four stacks, with no filter.
#[test]
fn build_empty_reverses_each_stack() {
    let (_, [a, b, c], [d1, d2]) = o4();
    let input = LcStacks {
        g: vec![a, b, c],
        v: vec![vd(d1), vd(d2)],
        d: vec![d2, d1],
        fixed: vec![c, a],
    };
    let out = input.build_empty();
    assert_eq!(out.g, vec![c, b, a]);
    assert_eq!(out.v, vec![vd(d2), vd(d1)]);
    assert_eq!(out.d, vec![d1, d2]);
    assert_eq!(out.fixed, vec![a, c]);
}

/// With a flag object, `apply_move_transforms` (0x701400) gives the move transform only to the flagged entries.
#[test]
fn apply_move_transforms_reads_only_the_flagged_entries() {
    use crate::model::transform::Transform2d;
    use crate::system::move_evaluate::{G_MOVE_TRANSFORM, ModelChanges};
    let (mut s, [a, b, c], _) = o4();
    let p = s.main;
    s.partitions[p].last_command = 4;
    let moved = Transform2d {
        tx: 2.0,
        ..Transform2d::IDENTITY
    };
    s.partitions[p].model_changes = Some(ModelChanges {
        nodes: vec![b, c],
        transforms: vec![moved; 2],
        flags: vec![0; 2],
    });
    assert!(s.lc_apply_move_transforms(p, &[a, c]));
    let k = s.globals.apply_state.slot();
    assert_eq!(s.g_nodes[b].flags & G_MOVE_TRANSFORM, 0);
    assert_ne!(s.g_nodes[c].flags & G_MOVE_TRANSFORM, 0);
    assert_eq!(s.geometry(c).slots.slots[k], moved);
    assert_eq!(s.geometry(b).slots.slots[k], Transform2d::IDENTITY);
}

/// A numeric node accepts the last chance (0x3611d0), and its slot 221 enters the nodes of its g records.
#[test]
fn a_numeric_node_enters_the_nodes_of_its_records() {
    let (mut s, [a, _, c], _) = o4();
    let mut sub = crate::numeric::subdiagram::Subdiagram::new(c, false);
    sub.g = vec![crate::numeric::subdiagram::NumericG::new(c)];
    s.g_nodes[a].subdiagram = Some(Box::new(sub));
    assert!(s.lc_ok(a));
    let mut lc = LastChance::new(a);
    assert!(s.enter_lc_subdiag(a, &mut lc, true));
    assert_eq!((lc.members.clone(), lc.sub.seed), (vec![c], c));
}

/// `make_under_defined` (0x60b8a0) gives the status 13 and the bits to the node.
#[test]
fn make_under_defined_writes_the_status_and_the_bits() {
    let (mut s, [.., c], _) = o4();
    s.make_under_defined(c, 16);
    assert_eq!((s.s_status(c), s.g_nodes[c].underdefined), (13, 16));
}

/// Write the partner (slot 162) and the byte +320 of the renormalised d node of `stacks`.
fn set_renormalised(s: &mut System<TestApp>, stacks: &LcStacks, partner: Id<DNode>, active: bool) {
    let r = s
        .split_nodes
        .renormalised
        .get_mut(&stacks.d[0])
        .expect("a renormalised d node");
    (r.partner, r.active) = (partner, active);
}

/// `circle_point_root_changed` (0x6704d0): `true` only if the point is on the other side of the centre in the apply
/// state 0, and `false` if the point is on the centre in one of the two states.
#[test]
fn circle_point_root_changed_compares_the_sides_in_the_state_0() {
    use crate::model::transform::Transform2d;
    let (mut s, [_, _, c], _) = o4();
    let circle = add(&mut s, 20, Shape::Circle([0.0, 0.0], 1.0));
    let offset = |s: &System<TestApp>| {
        let view = s.bond_globals().view;
        s.bond_geometry(c).value(&view) - s.bond_geometry(circle).value(&view)
    };
    assert!(
        !s.lc_circle_point_root_changed(circle, c),
        "the same side in the two states"
    );
    let k = s.globals.apply_state.slot();
    let geometry = s.g_nodes[c].geometry;
    s.geometries[geometry].slots.slots[k] = Transform2d {
        tx: -2.0,
        ty: -2.0,
        ..Transform2d::IDENTITY
    };
    let now = offset(&s);
    let state = std::mem::take(&mut s.globals.apply_state);
    let before = offset(&s);
    s.globals.apply_state = state;
    assert!(
        now.dot(before) < 0.0,
        "the transform moves c to the other side: {now:?} {before:?}"
    );
    assert!(s.lc_circle_point_root_changed(circle, c));
    s.geometries[geometry].slots.slots[k] = Transform2d {
        tx: -1.0,
        ty: -1.0,
        ..Transform2d::IDENTITY
    };
    assert!(
        !s.lc_circle_point_root_changed(circle, c),
        "c is on the centre in the state 4"
    );
}
