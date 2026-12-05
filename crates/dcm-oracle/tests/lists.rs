//! Read the node lists of each partition at points inside a solve, on the original and on the port, and find the
//! first point where they are different. The probes found the cause of two list orders: a second solve with a
//! passive bond, and a bond list with no sort (the slot 25 of `order_dcm`, refer to `System::order_dcm`).
//!
//! Each probe plays the steps of a scenario before the probed solve on the two libraries. Then a hook does the
//! steps of the partition solve one at a time, and reads the lists after each step:
//!
//! - The second solve (`evaluate`, 0x64f570): for each partition in the stack order, `reset(false, false, false,
//!   false)`, `order_dcm`, `prepare(1)`, and `resolve_geometries`.
//! - The first solve (`re_evaluate`, `re_evaluate_compute` 0x64f940): `partition()`, then for each partition
//!   `prepare(6)` and `resolve_geometries`.
//!
//! The probe does not refresh the caches (`update_cache`) and does not call `set_solving_mode` and `save_state`.
//! These steps do not move a node. The last lists of each probe agree with the lists after the public call.
//!
//! The comparison gives two first points: one for the g and d lists, and one for the bond lists of the g nodes.
//! Run with `cargo test -p dcm-oracle --test lists -- --nocapture` to see the lists.
//!
//! Each probe of the original that calls a step of a partition solve calls `PartitionSteps::prepare_for_delete` after
//! its last read. `prepare_for_resolve` (0x64eaf0) makes direction alignment nodes in `initialise_type_classes`
//! (0x280fc0). Each node holds a pointer to the direction alignment table of the partition that made it. A public
//! solve erases these nodes in the `reset` of its next `prepare`, but a probe stops before that step.
//!
//! Without the reset, `merge_all` (0x6a7540) in the delete of the system deletes that partition and its table. Then
//! `erase_all` (0x630fb0) of the remaining partition erases the g node, and `DCM2_direction_alignment_node::erase`
//! (0x3b9e50) reads the deleted table. If the released memory holds a value that is not zero at +16 of the table, the
//! function gets null from `type_nodes(2)` (0xb38100). Then the process stops with SIGSEGV. In
//! `the_util_counts_of_the_circles`, the probes of `o4_tangent_circles` stopped in 12 of 300 runs (measured). With
//! `GLIBC_TUNABLES=glibc.malloc.perturb=85`, that test and `the_lists_inside_the_last_solve` stopped in each run.
//!
//! The port can panic with "safe_delete of a partition with g nodes" in the delete after a probe. The cause is the
//! state that the probe steps leave in the port. The run of the port catches the panic, and the test ignores it.

use std::cell::RefCell;
use std::collections::HashMap;
use std::ffi::c_void;
use std::path::Path;

use dcm_core::construct::geometry::{BondGeometry, ViewContext};
use dcm_core::model::arena::Id;
use dcm_core::model::list::nodes_of;
use dcm_core::model::transform::Transform2d;
use dcm_core::model::view::ApplyState;
use dcm_core::system::{Partition, System};
use dcm_oracle::frustum::observe_callbacks;
use dcm_oracle::lists::{
    GeometryCalls, GeometryState, NO_ID, PartitionLists, PartitionSteps, SplitFacts, UtilCalls, UtilCounts,
    original_geometry_state, original_partitions, original_system_lists, port_g_node, port_geometry_state,
    port_util_counts,
};
use dcm_oracle::model::app_id;
use dcm_oracle::port::{PortApp, PortRunner};
use dcm_oracle::transform::{TransformValue, Transforms};
use dcm_oracle::{Hook, Oracle, Runner, Scenario, acquire};

/// Read a scenario file.
fn scenario(file: &str) -> Scenario {
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("scenarios")
        .join(format!("{file}.json"));
    Scenario::read(&path).unwrap_or_else(|error| panic!("cannot read {}: {error}", path.display()))
}

/// Return a copy of a scenario with only its first `steps` steps.
fn cut(scenario: &Scenario, steps: usize) -> Scenario {
    let mut s = scenario.clone();
    s.steps.truncate(steps);
    s
}

/// Return the map from a node pointer of the original to its scenario id. O(n) in the nodes.
fn id_map(hook: &Hook, scenario: &Scenario) -> HashMap<usize, u32> {
    scenario
        .geometry
        .iter()
        .map(|g| g.id)
        .chain(scenario.dimensions.iter().map(|d| d.id))
        .filter_map(|id| hook.node(id).map(|node| (node.addr(), id)))
        .collect()
}

/// The lists of all partitions at one point of a probe: a name, and the lists in the order of the partition list.
type Point = (String, Vec<PartitionLists>);

/// Play `scenario` on the original, then call `steps` with the system and a function that reads its lists. O(n)
/// for each read.
fn original_probe(
    oracle: &Oracle,
    scenario: &Scenario,
    steps: impl FnOnce(*mut c_void, &dyn Fn() -> Vec<PartitionLists>) -> Vec<Point>,
) -> Vec<Point> {
    let (_, points) = Runner::original(oracle)
        .run_with(scenario, |hook| {
            let ids = id_map(hook, scenario);
            let ds = hook.ds().cast::<c_void>();
            // SAFETY: the system is active during the hook.
            let read = || unsafe { original_system_lists(ds, |node| ids.get(&node.addr()).copied()) };
            steps(ds, &read)
        })
        .expect("run the scenario on the original");
    points
}

/// Play `scenario` on the port, then call `steps` with the system.
fn port_probe(scenario: &Scenario, steps: impl FnOnce(&mut System<PortApp>) -> Vec<Point>) -> Vec<Point> {
    let (run, points) = PortRunner
        .run_with(scenario, steps)
        .expect("run the scenario on the port");
    points.unwrap_or_else(|| panic!("the port stopped: {:?}", run.stop))
}

/// Return the lists of all partitions of the port, in the order of the partition list.
fn port_read(system: &System<PortApp>) -> Vec<PartitionLists> {
    dcm_oracle::lists::port_system_lists(system)
}

/// Return the stack order of a partition list: from the tail to the head (`stack_partitions`, notes 110.3).
fn stack<T: Copy>(list: &[T]) -> Vec<T> {
    list.iter().rev().copied().collect()
}

/// The steps of a partition solve that a probe does on each partition of the stack.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Step {
    /// `partition()` of the manager
    Partition,
    /// `reset(false, false, false, false)`
    Reset,
    /// `order_dcm()`
    OrderDcm,
    /// `prepare(command, &last, false)`
    Prepare(i32),
    /// `prepare_for_resolve(0, null, false, false)`: the first step of `resolve_geometries`
    PrepareForResolve,
    /// `pre_process_constraints()`: step 4 of `prepare_for_resolve`
    PreProcessConstraints,
    /// `resolve_geometries(0, null, 0, false, false)`
    ResolveGeometries,
}

/// Do `steps` on the original, and read the lists after each step.
fn original_steps(oracle: &Oracle, functions: &PartitionSteps, scenario: &Scenario, steps: &[Step]) -> Vec<Point> {
    original_probe(oracle, scenario, |ds, read| {
        let mut points = vec![("start".to_owned(), read())];
        for &step in steps {
            // SAFETY: the system and its run are active during the hook.
            unsafe {
                if step == Step::Partition {
                    functions.partition(ds);
                } else {
                    for p in stack(&original_partitions(ds)) {
                        match step {
                            Step::Reset => functions.reset(p, false, false, false, false),
                            Step::OrderDcm => functions.order_dcm(p),
                            Step::Prepare(command) => assert!(functions.prepare(p, command, false)),
                            Step::PrepareForResolve => assert!(functions.prepare_for_resolve(p)),
                            Step::PreProcessConstraints => functions.pre_process_constraints(p),
                            Step::ResolveGeometries => {
                                functions.resolve_geometries(p);
                            }
                            Step::Partition => unreachable!("the partition step is above"),
                        }
                    }
                }
            }
            points.push((format!("{step:?}"), read()));
        }
        // SAFETY: the system and its run are active during the hook.
        unsafe { functions.prepare_for_delete(ds) };
        points
    })
}

/// Do `steps` on the port, and read the lists after each step.
fn port_steps(scenario: &Scenario, steps: &[Step]) -> Vec<Point> {
    port_probe(scenario, |system| {
        let mut points = vec![("start".to_owned(), port_read(system))];
        for &step in steps {
            if step == Step::Partition {
                system.partition();
            } else {
                let partitions: Vec<Id<Partition>> = stack(&system.partition_list);
                for p in partitions {
                    match step {
                        Step::Reset => system.reset(p, false),
                        Step::OrderDcm => system.order_dcm(p),
                        Step::Prepare(command) => assert!(system.prepare(p, command, false)),
                        Step::PrepareForResolve => assert!(system.prepare_for_resolve(p, &[])),
                        Step::PreProcessConstraints => system.pre_process_constraints(p),
                        Step::ResolveGeometries => {
                            system.resolve_geometries(p);
                        }
                        Step::Partition => unreachable!("the partition step is above"),
                    }
                }
            }
            points.push((format!("{step:?}"), port_read(system)));
        }
        points
    })
}

/// Return the lists of the original after all steps of `scenario`.
fn original_end(oracle: &Oracle, scenario: &Scenario) -> Vec<PartitionLists> {
    original_probe(oracle, scenario, |_, read| vec![("end".to_owned(), read())])
        .remove(0)
        .1
}

/// Return the lists of the port after all steps of `scenario`.
fn port_end(scenario: &Scenario) -> Vec<PartitionLists> {
    port_probe(scenario, |system| vec![("end".to_owned(), port_read(system))])
        .remove(0)
        .1
}

/// The first points where the two libraries are different: for the g and d lists, and for the bond lists. `None`
/// means that the libraries agree at each point.
#[derive(Clone, PartialEq, Eq, Debug)]
struct FirstDifferent {
    /// The first point where a g list or the dimension list is different
    lists: Option<String>,
    /// The first point where a bond list is different
    bonds: Option<String>,
}

/// Return a copy of the lists of each partition with no bond lists.
fn without_bonds(lists: &[PartitionLists]) -> Vec<PartitionLists> {
    lists
        .iter()
        .map(|l| PartitionLists {
            bonds: Vec::new(),
            ..l.clone()
        })
        .collect()
}

/// Print the points of the two libraries side by side, and return the first points where they are different.
fn first_different(name: &str, original: &[Point], port: &[Point]) -> FirstDifferent {
    let mut first = FirstDifferent {
        lists: None,
        bonds: None,
    };
    for ((point, a), (_, b)) in original.iter().zip(port) {
        let lists_same = without_bonds(a) == without_bonds(b);
        let mark = match (lists_same, a == b) {
            (true, true) => "same",
            (true, false) => "DIFFERENT bonds",
            (false, _) => "DIFFERENT lists",
        };
        eprintln!("{name} {point}: {mark}");
        for (index, (x, y)) in a.iter().zip(b).enumerate() {
            if !x.is_empty() || !y.is_empty() {
                eprintln!("  P{index} original {x}\n  P{index} port     {y}");
            }
        }
        if !lists_same && first.lists.is_none() {
            first.lists = Some(point.clone());
        }
        let bonds_same = a.iter().map(|l| &l.bonds).eq(b.iter().map(|l| &l.bonds));
        if !bonds_same && first.bonds.is_none() {
            first.bonds = Some(point.clone());
        }
    }
    first
}

/// The steps of the second solve (`evaluate`) of a partition.
const EVALUATE: [Step; 4] = [Step::Reset, Step::OrderDcm, Step::Prepare(1), Step::ResolveGeometries];

/// The steps of the first solve (`re_evaluate`) of a new partition.
const RE_EVALUATE: [Step; 3] = [Step::Partition, Step::Prepare(6), Step::ResolveGeometries];

/// The first steps of the first solve of a new partition, through `prepare_for_resolve`.
const PRE_RESOLVE: [Step; 3] = [Step::Partition, Step::Prepare(6), Step::PrepareForResolve];

/// The first steps of the first solve of a new partition, through `pre_process_constraints`.
const PRE_PROCESS: [Step; 3] = [Step::Partition, Step::Prepare(6), Step::PreProcessConstraints];

/// Only `partition()` of the first solve.
const PARTITION: [Step; 1] = [Step::Partition];

/// Probe the solve that is the step `solve - 1` of a scenario on the two libraries with `steps`. If the last step is
/// `resolve_geometries`, make sure that the last lists of each probe agree with the lists after the public call.
/// Return the first points where the libraries are different.
fn probe(oracle: &Oracle, functions: &PartitionSteps, file: &str, solve: usize, steps: &[Step]) -> FirstDifferent {
    let full = cut(&scenario(file), solve);
    let before = cut(&full, solve - 1);
    let original = original_steps(oracle, functions, &before, steps);
    let port = port_steps(&before, steps);
    let first = first_different(file, &original, &port);
    if steps.last() != Some(&Step::ResolveGeometries) {
        return first;
    }
    let original_full = original_end(oracle, &full);
    let port_full = port_end(&full);
    eprintln!("{file} after the public call:");
    for (index, (x, y)) in original_full.iter().zip(&port_full).enumerate() {
        eprintln!("  P{index} original {x}\n  P{index} port     {y}");
    }
    let last = |points: &[Point]| points.last().map(|(_, lists)| lists.clone()).unwrap_or_default();
    if without_bonds(&last(&original)) == without_bonds(&original_full) && last(&original) != original_full {
        // The compute can make passive bonds active again: the compute of a symmetric pair activates the bonds of its
        // star (slot 214, 0xae24e0), and the compute of a node with an internal equal distance activates the bonds of
        // the defining internal distance (slot 62, 0x402820). Then the bonds after the public call differ from the
        // bonds of the probe, and the two libraries must agree there.
        assert_eq!(
            original_full, port_full,
            "{file}: the libraries do not agree after the public call"
        );
        return first;
    }
    assert_eq!(
        last(&original),
        original_full,
        "{file}: the probe of the original does not agree with the public call"
    );
    assert_eq!(
        last(&port),
        port_full,
        "{file}: the probe of the port does not agree with the public call"
    );
    first
}

/// The probes: the scenario file, the number of steps through the probed solve, the steps of the probe, and the
/// measured first points where the libraries are different: for the lists, and for the bond lists.
///
/// The between-fixed d nodes of `prune_overconstrained` (0x644410) in `prepare_for_resolve` (0x64eaf0): in
/// `r5b_point_defined`, the fixed point 1 is on the fixed line 2, and the two libraries make a coincident between
/// them with no scenario id (0). At the end of `prune_overconstrained` its two bonds become passive and go to the tail
/// of their lists. The unknown list becomes [3, 1, 2] (the class buckets). After `resolve_geometries`, the resolved
/// lists are [2, 1, 3], and the passive bonds stay.
///
/// The three scenarios `k3b_*` of task K.3 b give a coincident of a point on a circle (passive), a concentric of a
/// point and a circle (active), and a tangent of two circles (passive).
///
/// In `k3b_shared_fixed_line`, `partition()` of the two libraries makes a part child (id 0) of the fixed line 1 for
/// the group of the point 3. The lists and the bonds agree through `resolve_geometries`: P1 [0, 3] with the bond of
/// the distance 11 on the child, and P2 [1, 2] with the bond of the distance 10 on the line. In `k3c_join_shared_line`,
/// the distance 12 merges the two partitions, and `undo_splits` of the merge gives the bond of the child back to the
/// line: the lists agree at the start of the second solve and after each step. A probe of the second solve of
/// `k3c_erase_shared_group` stopped the test process with a segmentation fault (in `DCM2_g_node::idim_sys` 0x5e0010
/// from `undo_splits` 0x6a64a0 in `merge_all`) when it did not reset its partitions before the delete. With
/// `PartitionSteps::prepare_for_delete`, that probe passes, and its lists and bonds agree. It is not in `CASES`.
///
/// In `o4_angle_lines`, the lists agree ([2, 3, 4, 1]), and the two libraries make the passive coincident between
/// the fixed line 1 and the fixed point 4. `passify_unusable_dimensions` (0x6305b0) of `pre_process_bf_bonds`
/// (0x6327b0) in `pre_process_constraints` (0x644050) makes the application coincident 13 between them passive before
/// that bond: slot 276 (`constraint_solvability_state`, 0x3ffe90) gives 1, and the probe through
/// `pre_process_constraints` shows the passive bonds after that step.
///
/// The two numeric scenarios of task N.3 have the same model. `n3_angle_lines_numerical` has the passive coincident
/// 13 of `o4_angle_lines`. `n3_angle_lines_numerical_free` has no constraint 13. In the two scenarios the unknown lists
/// agree after `prepare_for_resolve` ([2, 3, 4, 1]), thus the first seed of `seek_numerical` is the same in the two
/// libraries.
///
/// The first solve of `k2_not_consistent` has a node that fails. The lists agree after `resolve_geometries` and after
/// the public call.
///
/// In `k7_lines_and_circle_abort`, the lists agree through `resolve_geometries`.
///
/// The two scenarios with `split_radius` (task G.7) agree through `prepare_for_resolve`. After `resolve_geometries`, the
/// original gives these lists. In `o4_concentric_radius`: resolved [1, 2, 3, 0], with a node with no scenario id (0)
/// at the tail and an empty bond list, and the bonds 2:[1, 2][10, 13]. In `o4_tangent_circles`: resolved [3] and
/// unresolved [1, 2, 4], with no node with no scenario id.
///
/// The four over-defined scenarios agree after `resolve_geometries` and after the public call. The order of the
/// unresolved list is 1, 2, 4 in `o4_tangent_circles`, 5, 2, 1, 4 in `k2c_over_defined` and `k2c_over_defined_before`,
/// and 2, 3, 1, 4 in `k2_over_defined_point`. `jiggle_unresolved_list` walks the list in that order.
///
/// In `k6_chain_four`, the chain finder of `prepare_for_resolve` puts the chain g node (id 0) at the head of the
/// unknown list.
///
/// In `b4_midpoint_points` and `b4_midpoint_lines`, slot 89 of the MIDPOINT 11 (0x6e4560) in `pre_process_constraints`
/// puts the star g node (id 0) at the head of the unknown list, with the three bonds of its star d nodes. Each end
/// gets the active bond of its star d node at the head, and the bonds of the MIDPOINT become passive. After
/// `resolve_geometries`, the resolved list is [1, 2, 0, 3] in the two scenarios: the resolve of the centre 3 puts the
/// star at the head first. The star keeps the two active bonds of the ends, the centre keeps its bond, and the end 2
/// keeps its distance bond. The end 1 has no active bond.
///
/// In `b4_symmetric_points`, the activate of the SYMMETRIC 11 in `prepare` calls its slot 89 (0x413700). The symmetry
/// star g node (id 0) goes to the head of the unknown list, with the three bonds of its star d nodes. The bonds of the
/// SYMMETRIC become passive. After `resolve_geometries`, the resolved list is [3, 0, 2, 1, 0]: the line, the star, the
/// two points, and the symmetric pair (id 0). The point 2 resolves the pair, with the support of the distance 10.
/// The compute makes the bonds of the three star d nodes active again (slot 214 of the pair).
///
/// In `b4e_comsol_shared_end`, the lists and the bonds agree after `prepare_for_resolve` (with the prune), after
/// `resolve_geometries`, and after the public call. After the public call, the bonds of the original are different
/// from its bonds after `resolve_geometries`, for the cause that the paragraph of `b4_comsol` gives.
///
/// In `b4_equal_distance`, the lists and the bonds of the first solve agree after `resolve_geometries` and after the
/// public call. After `resolve_geometries`, the bonds of the point 1 are [11, 0, 10], and after the public call they
/// are [11, 10, 0]: the bond of the internal distance (no scenario id) is at the tail. The possible cause is the
/// activate and then the passify of the transient bonds of the defining internal distance in the compute (read
/// only). A probe of the second solve with the steps of `RE_EVALUATE` stopped the test process with a segmentation
/// fault (measured). That probe is not in `CASES`, and its cause is not examined.
///
/// In `s5_add_d3_stub`, the axis 3 of the SYMMETRIC 10 is free. After `resolve_geometries`, the resolved list is
/// [1, 2, 0, 3]: the two points, the star, and the axis. No symmetric pair occurs. The point 1 keeps no active bond,
/// the point 2 keeps the bond of the distance 11, the star keeps two of its three bonds active, and the axis keeps its
/// star bond. The compute of the point 2 then uses the symmetric axis of `support_propagation_transform` (0x2f8f10).
///
/// In `b4s_symmetric_lines`, the lists and the bonds agree after `prepare_for_resolve`, after `resolve_geometries`,
/// and after the public call.
///
/// In `b4_comsol`, the lists and the bonds of the two solves agree after `prepare_for_resolve`, after
/// `resolve_geometries`, and after the public call. After the public call, the points 1 and 2 have one more active
/// bond at the head of their bond lists: the bond of the internal distance (1, 2) of the EQUAL_DISTANCE 12, which has
/// no scenario id. The compute of the point 4 calls `restore_subgraph` (slot 62, 0x402820) of its internal distance
/// (1, 4). The hes node of that d node is before the defining hes node, thus the two bonds of the internal distance
/// (1, 2) become active (measured with `gdb`). The reset between the two computes of the solve makes them passive
/// (slot 271, 0x400d80), and the second compute makes them active again.
const CASES: &[Case] = &[
    ("b4_symmetric_points", 3, &PRE_PROCESS, [None, None]),
    ("b4_symmetric_points", 3, &PRE_RESOLVE, [None, None]),
    ("b4_symmetric_points", 3, &RE_EVALUATE, [None, None]),
    ("k6_chain_four", 9, &PRE_RESOLVE, [None, None]),
    ("r5b_line_angle", 4, &EVALUATE, [None, None]),
    ("r5b_point_on_line", 5, &EVALUATE, [None, None]),
    ("k3b_fixed_order", 10, &EVALUATE, [None, None]),
    ("k2_not_consistent", 5, &RE_EVALUATE, [None, None]),
    ("r5b_point_defined", 4, &RE_EVALUATE, [None, None]),
    ("r5b_point_defined", 4, &PRE_RESOLVE, [None, None]),
    ("k3b_point_on_fixed_circle", 4, &PRE_RESOLVE, [None, None]),
    ("k3b_point_at_fixed_centre", 4, &PRE_RESOLVE, [None, None]),
    ("k3b_point_at_fixed_centre", 4, &RE_EVALUATE, [None, None]),
    ("k3b_tangent_circles", 4, &PRE_RESOLVE, [None, None]),
    ("k3b_shared_fixed_line", 3, &RE_EVALUATE, [None, None]),
    ("k3c_join_shared_line", 9, &RE_EVALUATE, [None, None]),
    ("k3c_between_fixed_line", 5, &PARTITION, [None, None]),
    ("o4_angle_lines", 4, &PRE_RESOLVE, [None, None]),
    ("o4_angle_lines", 4, &PRE_PROCESS, [None, None]),
    ("n3_angle_lines_numerical", 4, &PRE_RESOLVE, [None, None]),
    ("n3_angle_lines_numerical_free", 4, &PRE_RESOLVE, [None, None]),
    ("k6_point_line_distance", 9, &PRE_RESOLVE, [None, None]),
    ("k6_point_line_distance_chain_only", 4, &RE_EVALUATE, [None, None]),
    ("k6_point_on_line", 10, &PRE_RESOLVE, [None, None]),
    ("k6_triangle", 9, &PRE_RESOLVE, [None, None]),
    ("k6_r5_chain", 9, &PRE_RESOLVE, [None, None]),
    ("k6_r5_star", 9, &PRE_RESOLVE, [None, None]),
    ("k6_two_points", 9, &PRE_RESOLVE, [None, None]),
    ("k6_components_and_free", 8, &PRE_RESOLVE, [None, None]),
    ("k7_lines_and_circle_abort", 5, &PRE_RESOLVE, [None, None]),
    ("k7_lines_and_circle_abort", 5, &RE_EVALUATE, [None, None]),
    ("o4_concentric_radius", 3, &PRE_RESOLVE, [None, None]),
    ("o4_rectangle", 3, &RE_EVALUATE, [None, None]),
    ("o4_tangent_circles", 4, &PRE_RESOLVE, [None, None]),
    ("b4_equal_radius", 3, &PRE_RESOLVE, [None, None]),
    ("b4_equal_radius", 3, &RE_EVALUATE, [None, None]),
    ("b4_midpoint_points", 3, &PRE_PROCESS, [None, None]),
    ("b4_midpoint_lines", 3, &PRE_PROCESS, [None, None]),
    ("b4_midpoint_points", 3, &PRE_RESOLVE, [None, None]),
    ("b4_midpoint_points", 3, &RE_EVALUATE, [None, None]),
    ("b4_midpoint_lines", 3, &RE_EVALUATE, [None, None]),
    ("b4e_comsol_shared_end", 9, &PRE_RESOLVE, [None, None]),
    ("o4_tangent_circles", 4, &RE_EVALUATE, [None, None]),
    ("k2c_over_defined", 5, &RE_EVALUATE, [None, None]),
    ("k2c_over_defined_before", 6, &RE_EVALUATE, [None, None]),
    ("k2_over_defined_point", 5, &RE_EVALUATE, [None, None]),
    ("s5_add_d3_stub", 6, &RE_EVALUATE, [None, None]),
    ("b4s_symmetric_lines", 9, &PRE_RESOLVE, [None, None]),
    ("b4s_symmetric_lines", 9, &RE_EVALUATE, [None, None]),
    ("b4_comsol", 10, &PRE_RESOLVE, [None, None]),
    ("b4_comsol", 10, &RE_EVALUATE, [None, None]),
    ("b4_comsol", 15, &RE_EVALUATE, [None, None]),
    ("b4e_comsol_shared_end", 9, &RE_EVALUATE, [None, None]),
    ("b4_equal_distance", 4, &RE_EVALUATE, [None, None]),
];

/// One probe of [`CASES`]: the file, the number of steps, the probe steps, and the first points for the lists and
/// for the bond lists.
type Case = (&'static str, usize, &'static [Step], [Option<&'static str>; 2]);

/// Return the transform state of the g node with the scenario id `id` after the first `steps` steps of `file`, on
/// the original and on the port.
fn geometry_states(oracle: &Oracle, file: &str, steps: usize, id: u32) -> (GeometryState, GeometryState) {
    let s = cut(&scenario(file), steps);
    let (_, original) = Runner::original(oracle)
        .run_with(&s, |hook| {
            let g = hook.node(id).expect("the g node of the original");
            // SAFETY: the system and the node are active during the hook.
            unsafe { original_geometry_state(g) }.expect("read the geometry of the original")
        })
        .expect("run the scenario on the original");
    let (run, port) = PortRunner
        .run_with(&s, |system| {
            let g = port_g_node(system, id).expect("the g node of the port");
            port_geometry_state(system, g)
        })
        .expect("run the scenario on the port");
    let port = port.unwrap_or_else(|| panic!("the port stopped: {:?}", run.stop));
    (original, port)
}

/// The transform state of line 3 of `r5_line_angle_distance` agrees after each step, through the incremental
/// `re_evaluate` (path B) of step 7. The flag word +372 is 1 from the first step: the constructor writes it.
#[test]
fn the_slots_of_the_line_around_the_incremental_re_evaluate() {
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    for steps in 1..=7 {
        let (original, port) = geometry_states(&oracle, "r5_line_angle_distance", steps, 3);
        eprintln!("after {steps} steps: original\n{original}\n  port\n{port}");
        assert_eq!(original.flags_372, 1, "the flag word +372 after {steps} steps");
        assert_eq!(original, port, "the transform state of line 3 after {steps} steps");
    }
}

/// The transform state of the free point 2 and the dragged point 3 of `k5_drag_point` agrees before the first drag
/// (6 steps), after it (7 steps), and after the undo to the previous state that follows (9 steps).
#[test]
fn the_slots_of_the_points_around_the_drag() {
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    for steps in [6, 7, 9] {
        for id in [2, 3] {
            let (original, port) = geometry_states(&oracle, "k5_drag_point", steps, id);
            eprintln!("point {id} after {steps} steps: original\n{original}\n  port\n{port}");
            assert_eq!(original, port, "the transform state of point {id} after {steps} steps");
        }
    }
}

/// The lists after the first drag of `k5_drag_point` (7 steps) agree. The refresh of the undo that follows reads
/// the unknown, the resolved, and the unresolved list from the head: thus the order of its `point_point` callbacks is
/// the order of the resolved list of the drag plan.
#[test]
fn the_lists_after_the_drag() {
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    let s = cut(&scenario("k5_drag_point"), 7);
    let (original, port) = (original_end(&oracle, &s), port_end(&s));
    eprintln!("original {original:?}");
    assert_eq!(original, port, "the lists after the drag");
}

/// The original computes the drag of `comsol_drag` (an undo of the previous state is possible) in the apply-transforms
/// state 4: the state of the g2 globals of point 2 (geometry +8, its dword +0) at the first `transform` callback.
/// The decompiled text of `drag` (0x438850) loses this argument of `set_apply_transforms`.
#[test]
fn the_original_computes_the_drag_in_the_state_4() {
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    let s = cut(&scenario("comsol_drag"), 11);
    let dynamic_evaluate = oracle.api().dynamic_evaluate;
    let (_, states) = Runner::original(&oracle)
        .run_with(&s, |hook| {
            let g = hook.node(2).expect("the g node of the original").expose_provenance();
            let mut nodes = vec![hook.node(3).expect("the dragged node")];
            let states = std::rc::Rc::new(RefCell::new(Vec::new()));
            let sink = std::rc::Rc::clone(&states);
            let guard = observe_callbacks(move |name| {
                let g = std::ptr::with_exposed_provenance::<u8>(g);
                // SAFETY: the node, its geometry, and the g2 globals are active during the run.
                let state = unsafe {
                    let geometry = g.add(208).cast::<*const u8>().read();
                    geometry.add(8).cast::<*const u8>().read().cast::<i32>().read()
                };
                sink.borrow_mut().push((name.to_owned(), state));
            });
            let mut matrix = [[1.0, 0.0, 1.0], [0.0, 1.0, 0.5], [0.0, 0.0, 1.0]];
            let mut pointers = vec![matrix.as_mut_ptr()];
            let mut values = vec![0.0];
            let mut kinds = vec![dcm_types::ffi::DCM_dragging_transformation(0)];
            let mut outcome = dcm_types::ffi::DCM_dragging_result(-1);
            // SAFETY: the system is active during the hook, and each array has one element.
            unsafe {
                dynamic_evaluate(
                    hook.ds(),
                    1,
                    nodes.as_mut_ptr().cast(),
                    pointers.as_mut_ptr(),
                    values.as_mut_ptr(),
                    kinds.as_mut_ptr(),
                    &raw mut outcome,
                    dcm_types::ffi::DCM_dragging_option(0),
                    dcm_types::ffi::DCM_solving_mode(1),
                )
            };
            drop(guard);
            states.take()
        })
        .expect("run the scenario on the original");
    let first = states.iter().find(|(name, _)| name == "transform");
    assert_eq!(first.map(|(_, state)| *state), Some(4));
}

/// Play the first `steps` steps of `file` on the original, then call `DCM_re_evaluate(ds, 1)`, and return the
/// transform state of the g node `id` at each callback of that call, with the name of the callback.
fn original_states_in_re_evaluate(oracle: &Oracle, file: &str, steps: usize, id: u32) -> Vec<(String, GeometryState)> {
    let s = cut(&scenario(file), steps);
    let re_evaluate = oracle.api().re_evaluate;
    let (_, states) = Runner::original(oracle)
        .run_with(&s, |hook| {
            let g = hook.node(id).expect("the g node of the original").expose_provenance();
            let states = std::rc::Rc::new(RefCell::new(Vec::new()));
            let sink = std::rc::Rc::clone(&states);
            let guard = observe_callbacks(move |name| {
                let g = std::ptr::with_exposed_provenance::<c_void>(g);
                // SAFETY: the node is active during the run.
                let state = unsafe { original_geometry_state(g) }.expect("read the geometry of the original");
                sink.borrow_mut().push((name.to_owned(), state));
            });
            // SAFETY: the system is active during the hook.
            unsafe { re_evaluate(hook.ds(), 1) };
            drop(guard);
            states.take()
        })
        .expect("run the scenario on the original");
    states
}

/// The compute of a line with two bonds in the state 4, from the transform slots before the compute.
#[derive(Clone, PartialEq, Debug)]
struct LineCompute {
    /// The transform of the state 4: slot 0 ∘ slot 1
    read: TransformValue,
    /// `value(true)` and `direction(true, true)` of the geometry
    view: [[f64; 2]; 2],
    /// The scenario ids of the d nodes of the bond list, from the head
    bonds: Vec<u32>,
    /// The root number of the node
    root: i32,
    /// The status and T of `DCM2_rigid_set_g_g_compute` with the first two bonds and the propagation
    t: (i32, TransformValue),
    /// The status and T of the same call with no propagation
    t_plain: (i32, TransformValue),
}

/// Convert a transform value of the oracle with a kind-0 scale to the transform of the port.
fn to_core(value: &TransformValue) -> Transform2d {
    assert_eq!(value.scale.kind(), 0, "the probe writes only kind-0 transforms");
    Transform2d {
        offset_1: value.offset_1,
        offset_2: value.offset_2,
        c: value.c,
        s: value.s,
        tx: value.tx,
        ty: value.ty,
        ..Transform2d::IDENTITY
    }
}

/// Play the first `steps` steps of `file`, write each `(k, value)` of `slots` into slot k of the g node `id`, and
/// measure [`LineCompute`] in the state 4 on the two libraries. The original gets its slots and its state back after
/// the measure.
///
/// The other slots and the cached values stay as the solve left them. After a solve in the state 4, slot 1 is the
/// inverse of slot 0 before the compute (`reset_for_compute`), and the cache holds the geometry that the compute read.
fn line_computes(
    oracle: &Oracle,
    file: &str,
    steps: usize,
    id: u32,
    slots: &[(usize, TransformValue)],
) -> [LineCompute; 2] {
    let s = cut(&scenario(file), steps);
    let transforms = Transforms::load(oracle).expect("find the transform functions of the original");
    let calls = GeometryCalls::load(oracle).expect("find the geometry functions of the original");
    let (_, original) = Runner::original(oracle)
        .run_with(&s, |hook| {
            let ids = id_map(hook, &s);
            let g = hook.node(id).expect("the g node of the original");
            // SAFETY: the system, the node, and its bonds are active during the hook. The h node holds its d node at
            // +56.
            unsafe {
                let after = original_geometry_state(g)
                    .expect("read the geometry of the original")
                    .slots;
                for (k, value) in slots {
                    GeometryCalls::write_slot(g, *k, value).expect("write a slot");
                }
                let old = GeometryCalls::set_apply_state(g, 4);
                let read = calls.transform(&transforms, g).expect("read the transform");
                let (p, d) = GeometryCalls::value_and_direction(g);
                let hs = GeometryCalls::bonds(g);
                let bonds = hs
                    .iter()
                    .map(|&h| {
                        let d = h.cast::<u8>().add(56).cast::<*const c_void>().read();
                        ids.get(&d.addr()).copied().unwrap_or(NO_ID)
                    })
                    .collect();
                let root = calls.root_number(g);
                let t = calls
                    .rigid_set_g_g_compute(&transforms, hs[0], hs[1], root, true)
                    .expect("read T");
                let t_plain = calls
                    .rigid_set_g_g_compute(&transforms, hs[0], hs[1], root, false)
                    .expect("read T");
                GeometryCalls::set_apply_state(g, old);
                for (k, _) in slots {
                    GeometryCalls::write_slot(g, *k, &after[*k]).expect("write a slot back");
                }
                LineCompute {
                    read,
                    view: [p, d],
                    bonds,
                    root,
                    t,
                    t_plain,
                }
            }
        })
        .expect("run the scenario on the original");
    let (run, port) = PortRunner
        .run_with(&s, |system| {
            let g = port_g_node(system, id).expect("the g node of the port");
            for (k, value) in slots {
                system.geometry_mut(g).slots.slots[*k] = to_core(value);
            }
            system.globals.apply_state = ApplyState(4);
            let r = system.globals.resolutions;
            let view = ViewContext {
                state: ApplyState(4),
                angular: r.angular,
                epsilon: r.relative,
                renorm: false,
            };
            let geometry = system.geometry(g);
            let bond = BondGeometry {
                kind: geometry.kind,
                value: geometry.cached.expect("a cached value"),
                slots: geometry.slots,
                copy: false,
                frustum: None,
                spline: None,
                offset: None,
                conic: None,
                parametric: None,
                copy_parametric: None,
                identity: None,
            };
            let read = TransformValue::from_core(&bond.transform(&view));
            let (p, d) = (bond.value(&view), bond.direction(&view));
            let hs = nodes_of(&system.bonds, &system.bond_lists, system.g_nodes[g].bonds);
            let bonds = hs
                .iter()
                .map(|&h| {
                    let app = system.d_nodes[system.bonds[h].d_node].app;
                    app_id(std::ptr::without_provenance(app.addr())).unwrap_or(NO_ID)
                })
                .collect();
            let root = system.g_nodes[g].root_number;
            let mut t = Transform2d::IDENTITY;
            let status = system.rigid_set_g_g_compute(hs[0], hs[1], root, true, false, &mut t);
            let mut t_plain = Transform2d::IDENTITY;
            let status_plain = system.rigid_set_g_g_compute(hs[0], hs[1], root, false, false, &mut t_plain);
            LineCompute {
                read,
                view: [[p.x, p.y], [d.x, d.y]],
                bonds,
                root,
                t: (status as i32, TransformValue::from_core(&t)),
                t_plain: (status_plain as i32, TransformValue::from_core(&t_plain)),
            }
        })
        .expect("run the scenario on the port");
    let port = port.unwrap_or_else(|| panic!("the port stopped: {:?}", run.stop));
    [original, port]
}

/// The compute of line 3 of `r5_line_angle_distance` in the incremental `re_evaluate` (path B) gives the same T on
/// the two libraries: in the state of the solve, and with a slot 0 that is not the identity.
#[test]
fn the_compute_of_the_line_in_the_incremental_re_evaluate() {
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    let file = "r5_line_angle_distance";
    let (before, _) = geometry_states(&oracle, file, 6, 3);
    let (after, _) = geometry_states(&oracle, file, 7, 3);
    // The state of the compute: `reset_for_compute` wrote the identity into slot 0 (the flag +372) and the
    // inverse of the old slot 0 into slot 1. Thus the probe T is slot 0 after the solve.
    let [original, port] = line_computes(&oracle, file, 7, 3, &[(0, TransformValue::IDENTITY)]);
    eprintln!("the state of the compute: original {original:#?}\nport {port:#?}");
    assert_eq!(original.t.1, after.slots[0], "the probe T is the T of the solve");
    assert_eq!(original, port, "the compute in the state of the solve");
    // A slot 0 that is not the identity: the transform of the state 4 is near the identity, but not equal to it.
    // The copies of the geometry normalise the cached direction before the rotation (0x5bcd40).
    let [original, port] = line_computes(&oracle, file, 7, 3, &[(0, before.slots[0])]);
    assert_eq!(original, port, "the compute with the slot 0 of the last solve");
}

/// Play the first `steps` steps of `file` on the two libraries, write `slots` into the g node `id` as
/// [`line_computes`] does, and do the steps of the post mode of path B on the partition of the node: `prepare(6)`,
/// the apply-transforms state 4, `reset_for_compute(false)`, `initialise_step_handlers(true)`, and
/// `compute_resolved(false, false, false)`. Return the transform state of the node after `prepare` and after each
/// of the three other steps.
fn path_b_steps(
    oracle: &Oracle,
    file: &str,
    steps: usize,
    id: u32,
    slots: &[(usize, TransformValue)],
) -> [Vec<GeometryState>; 2] {
    let s = cut(&scenario(file), steps);
    let functions = PartitionSteps::load(oracle).expect("find the partition steps of the original");
    let (_, original) = Runner::original(oracle)
        .run_with(&s, |hook| {
            let ids = id_map(hook, &s);
            let g = hook.node(id).expect("the g node of the original");
            // SAFETY: the system, its partitions, and the node are active during the hook.
            unsafe {
                for (k, value) in slots {
                    GeometryCalls::write_slot(g, *k, value).expect("write a slot");
                }
                let lists = original_system_lists(hook.ds().cast(), |node| ids.get(&node.addr()).copied());
                let index = lists
                    .iter()
                    .position(|l| l.resolved.contains(&id))
                    .expect("a partition resolves the node");
                let p = original_partitions(hook.ds().cast())[index];
                let read = || original_geometry_state(g).expect("read the geometry of the original");
                assert!(functions.prepare(p, 6, false), "prepare of the original");
                let mut states = vec![read()];
                let old = GeometryCalls::set_apply_state(g, 4);
                assert_eq!(functions.compute_steps(p, false), [true; 3]);
                states.push(read());
                GeometryCalls::set_apply_state(g, old);
                functions.prepare_for_delete(hook.ds().cast());
                states
            }
        })
        .expect("run the scenario on the original");
    let (run, port) = PortRunner
        .run_with(&s, |system| {
            let g = port_g_node(system, id).expect("the g node of the port");
            for (k, value) in slots {
                system.geometry_mut(g).slots.slots[*k] = to_core(value);
            }
            let p = system.partition_of(g);
            assert!(system.prepare(p, 6, false), "prepare of the port");
            let mut states = vec![port_geometry_state(system, g)];
            let old = std::mem::replace(&mut system.globals.apply_state, ApplyState(4));
            let done = [
                system.reset_for_compute(p, false),
                system.initialise_step_handlers(p, true),
                system.compute_resolved(p, false, false, false),
            ];
            assert_eq!(done, [true; 3]);
            states.push(port_geometry_state(system, g));
            system.globals.apply_state = old;
            states
        })
        .expect("run the scenario on the port");
    let port = port.unwrap_or_else(|| panic!("the port stopped: {:?}", run.stop));
    [original, port]
}

/// The steps of path B from `prepare` thru `compute_resolved` give the same transform state of line 3 on the two
/// libraries. The probe starts after the second solve, with slots 0 and 1 as they were before that solve. Thus
/// the last state is the state after the solve.
#[test]
fn the_steps_of_path_b_move_the_line_as_the_original() {
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    let file = "r5_line_angle_distance";
    let (before, _) = geometry_states(&oracle, file, 6, 3);
    let (after, _) = geometry_states(&oracle, file, 7, 3);
    let slots = [(0, before.slots[0]), (1, before.slots[1])];
    let [original, port] = path_b_steps(&oracle, file, 7, 3, &slots);
    for (name, (o, p)) in ["prepare", "compute_resolved"].iter().zip(original.iter().zip(&port)) {
        eprintln!("after {name}: original\n{o}\n  port\n{p}");
    }
    assert_eq!(original, port, "the transform states of the steps");
    assert_eq!(
        original[1].slots[..2],
        after.slots[..2],
        "the steps give the slots 0 and 1 of the solve"
    );
}

/// The transform state of line 3 at the `transform` callback of the incremental `re_evaluate` of the original is
/// the state of the port after that step.
#[test]
fn the_state_at_the_output_of_the_incremental_re_evaluate() {
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    let file = "r5_line_angle_distance";
    let states = original_states_in_re_evaluate(&oracle, file, 6, 3);
    let names: Vec<&str> = states.iter().map(|(name, _)| name.as_str()).collect();
    eprintln!("the callbacks of the step: {names:?}");
    let output = states
        .iter()
        .find_map(|(name, state)| (name == "transform").then_some(state))
        .expect("the original sends the transform of line 3");
    let (_, port) = geometry_states(&oracle, file, 7, 3);
    assert_eq!(*output, port);
}

/// The transform states of the free nodes of `k7_lines_and_circle_abort` after its first solve, and the compute of
/// line 2 from the state of the solve.
///
/// Point 4 agrees. Line 2 gets the other tangent of the two lines through point 4 at the distance 3 from point 1, and
/// line 5 follows line 2. The cause is the root 1 of the dimension data of DISTANCE 10: `t_ll_pp` (0xb22580) reads it
/// through the side value. With the call of `set_root_number` in `activate_roots`, all slots of the three nodes and
/// the T of line 2 agree.
#[test]
fn the_states_after_the_first_solve_of_k7() {
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    for id in [2, 4, 5] {
        let (original, port) = geometry_states(&oracle, "k7_lines_and_circle_abort", 5, id);
        eprintln!("node {id}: original\n{original}\n  port\n{port}");
        assert_eq!(original, port, "the transform state of node {id}");
    }
    let [original, port] = line_computes(
        &oracle,
        "k7_lines_and_circle_abort",
        5,
        2,
        &[(0, TransformValue::IDENTITY)],
    );
    eprintln!("the compute of line 2: original {original:#?}\nport {port:#?}");
    assert_eq!(original, port, "the compute of line 2");
}

/// The roots of a d node: the two roots of the dimension data (+100, +104) and the two circle roots (+240, +244).
type DimensionRoots = ([i32; 2], [i32; 2]);

/// The vtable slot of the dimension data of a d node (`compute_dimension_data`, 0x3fe270, calls it).
const SLOT_DIMENSION_DATA: usize = 40;

/// Return the roots of the d node `id` of the original after the first `steps` steps of `file`, and the same for
/// the port after [`System::set_root_number`] on that node.
fn dimension_roots(oracle: &Oracle, file: &str, steps: usize, id: u32) -> [DimensionRoots; 2] {
    let s = cut(&scenario(file), steps);
    let (_, original) = Runner::original(oracle)
        .run_with(&s, |hook| {
            let d = hook.node(id).expect("the d node of the original");
            // SAFETY: the d node is active during the hook. Slot 40 of its vtable gives its dimension data. The roots
            // are dwords at +100 and +104 of the dimension data, and the circle roots at +240 and +244 of the d node.
            unsafe {
                let vtable = d.cast::<*const *const c_void>().read();
                let data: unsafe extern "C" fn(*const c_void) -> *const u8 =
                    std::mem::transmute(vtable.add(SLOT_DIMENSION_DATA).read());
                let data = data(d.cast_const());
                let dword = |base: *const u8, offset: usize| base.add(offset).cast::<i32>().read();
                let base = d.cast::<u8>().cast_const();
                (
                    [dword(data, 100), dword(data, 104)],
                    [dword(base, 240), dword(base, 244)],
                )
            }
        })
        .expect("run the scenario on the original");
    let (run, port) = PortRunner
        .run_with(&s, |system| {
            let d = system
                .d_nodes
                .iter()
                .find(|(_, node)| app_id(std::ptr::without_provenance(node.app.addr())) == Some(id))
                .map(|(d, _)| d)
                .expect("the d node of the port");
            system.set_root_number(d);
            let node = &system.d_nodes[d];
            (node.data.roots, node.circle_roots)
        })
        .expect("run the scenario on the port");
    let port = port.unwrap_or_else(|| panic!("the port stopped: {:?}", run.stop));
    [original, port]
}

/// After `add_all` of `k7_lines_and_circle_abort`, the original holds the roots [1, 1] for the d nodes 10 and 13, and
/// [2, 2] for the d node 16. `DCM2_d_node::activate(true)` (0x414b30) writes them with `set_root_number(0)`
/// (0x4013c0). The port gives the same roots with [`System::set_root_number`]. The first solve does not change them
/// in the original (measured through step 5).
#[test]
fn the_dimension_roots_of_k7() {
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    for id in [10, 12, 13, 15, 16] {
        let [original, port] = dimension_roots(&oracle, "k7_lines_and_circle_abort", 2, id);
        eprintln!("after add_all, d node {id}: original {original:?} port {port:?}");
        assert_eq!(original, port, "the roots of the d node {id}");
    }
}

/// The fields of a d node of the original that `passify_unusable_dimensions` (0x6305b0) writes.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
struct UnusableState {
    /// The result of slot 276 (`constraint_solvability_state(0, 0, false)`, 0x3ffe90) before the step
    solvability: i32,
    /// The three internal statuses (+72, +76, +80) after the step
    statuses: [i32; 3],
    /// The flag word +228 after the step
    flags_228: u32,
    /// The flag word +296 after the step
    flags_296: u32,
}

/// The symbol of `DCM2_d_node::constraint_solvability_state(DCM2_cs_bond_members, DCM2_cs_graph, bool)`.
const SOLVABILITY: &str = "_ZN11DCM2_d_node28constraint_solvability_stateE20DCM2_cs_bond_members13DCM2_cs_graphb";

/// Play the first `steps` steps of `file` on the original, do `partition()` and `prepare(6)`, read slot 276 of the d
/// node `id`, do `pre_process_constraints`, and read the fields of the d node.
fn original_unusable_state(oracle: &Oracle, file: &str, steps: usize, id: u32) -> UnusableState {
    let s = cut(&scenario(file), steps);
    let functions = PartitionSteps::load(oracle).expect("find the partition steps of the original");
    let locator = dcm_oracle::internal::Locator::get(oracle).expect("read the symbols of the original");
    // SAFETY: the signature comes from the decompiled text of the function.
    let solvability: unsafe extern "C" fn(*mut c_void, i32, i32, bool) -> i32 =
        unsafe { locator.function(SOLVABILITY) }.expect("find slot 276 of the d node");
    let (_, state) = Runner::original(oracle)
        .run_with(&s, |hook| {
            let d = hook.node(id).expect("the d node of the original");
            // SAFETY: the system, its partitions, and the d node are active during the hook. The offsets come from
            // the decompiled text of `DCM2_s_node::set_status`, `set_unusable_status`, and `prune_with_t_nodes`.
            unsafe {
                assert!(functions.partition(hook.ds().cast()));
                for p in stack(&original_partitions(hook.ds().cast())) {
                    assert!(functions.prepare(p, 6, false));
                }
                let solvability = solvability(d, 0, 0, false);
                for p in stack(&original_partitions(hook.ds().cast())) {
                    functions.pre_process_constraints(p);
                }
                let base = d.cast::<u8>();
                let dword = |offset: usize| base.add(offset).cast::<i32>().read();
                let flags = |offset: usize| base.add(offset).cast::<u32>().read();
                let state = UnusableState {
                    solvability,
                    statuses: [dword(72), dword(76), dword(80)],
                    flags_228: flags(228),
                    flags_296: flags(296),
                };
                functions.prepare_for_delete(hook.ds().cast());
                state
            }
        })
        .expect("run the scenario on the original");
    state
}

/// The coincident 13 of `o4_angle_lines` is between the fixed line 1 and the fixed point 4. Slot 276 gives 1 (the
/// two ends are fixed, no end is frozen, and no lock fixes an end). Thus `passify_unusable_dimensions` makes it
/// passive at once.
#[test]
fn the_coincident_between_two_fixed_geometries_is_unusable() {
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    let original = original_unusable_state(&oracle, "o4_angle_lines", 3, 13);
    let port = port_unusable_state("o4_angle_lines", 3, 13);
    eprintln!("the coincident 13 of o4_angle_lines: original {original:?}\n  port {port:?}");
    assert_eq!(original.solvability, 1);
    assert_eq!(original, port);
}

/// The port side of [`original_unusable_state`]. The port keeps only bit 6 (0x40) of +228, and the full word +296.
fn port_unusable_state(file: &str, steps: usize, id: u32) -> UnusableState {
    let s = cut(&scenario(file), steps);
    let (run, state) = PortRunner
        .run_with(&s, |system| {
            system.partition();
            for p in stack(&system.partition_list) {
                assert!(system.prepare(p, 6, false));
            }
            let d = system
                .d_nodes
                .iter()
                .find(|(_, node)| app_id(std::ptr::without_provenance(node.app.addr())) == Some(id))
                .map(|(d, _)| d)
                .expect("the d node of the port");
            let solvability = system.constraint_solvability_state(d, 0);
            for p in stack(&system.partition_list) {
                system.pre_process_constraints(p);
            }
            let node = &system.d_nodes[d];
            UnusableState {
                solvability,
                statuses: node.s_status,
                flags_228: if node.unusable { 0x40 } else { 0 },
                flags_296: node.flags,
            }
        })
        .expect("run the scenario on the port");
    state.unwrap_or_else(|| panic!("the port stopped: {:?}", run.stop))
}

/// The chain finder of the original makes a chain g node (no scenario id) in `k6_chain_four` and divides the square
/// of `k6_square` into two chains. The probe reads the lists after `prepare_for_resolve` and after
/// `resolve_geometries`.
///
/// - `k6_chain_four`: the chain is at the head of the unknown list. From the tail, the resolved list gives the order
///   of the resolve: the chain, the inner members 3 and 2, the variable g node, and then the ends 4 and 1.
/// - `k6_square`: two chains are at the head of the unknown list. Each has an internal d node between 1 and 3.
#[test]
fn the_chains_of_the_original() {
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    let functions = PartitionSteps::load(&oracle).expect("find the partition steps of the original");
    let cases: [(&str, &[u32], &[u32]); 2] = [
        ("k6_chain_four", &[0, 2, 3, 4, 1], &[1, 4, 0, 2, 3, 0]),
        ("k6_square", &[0, 0, 4, 2, 3, 1], &[1, 3, 0, 2, 0, 0, 4, 0]),
    ];
    for (file, unknown, resolved) in cases {
        let s = cut(&scenario(file), 8);
        let points = original_steps(&oracle, &functions, &s, &PRE_RESOLVE);
        for (point, lists) in &points {
            eprintln!("{file} {point}: {}", lists[0]);
        }
        assert_eq!(
            points[3].1[0].unknown, unknown,
            "{file}: the unknown list after the chain finder"
        );
        let points = original_steps(&oracle, &functions, &s, &RE_EVALUATE);
        eprintln!("{file} {}: {}", points[3].0, points[3].1[0]);
        assert_eq!(
            points[3].1[0].resolved, resolved,
            "{file}: the resolved list after the resolve"
        );
    }
}

/// The probe of the second solve of each scenario of `LIST_ORDER_AFTER_EVALUATE`, and of the first solve of
/// `r5b_point_defined`, gives the measured first differences of [`CASES`].
#[test]
fn the_lists_inside_the_last_solve() {
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    let functions = PartitionSteps::load(&oracle).expect("find the partition steps of the original");
    for &(file, solve, steps, [lists, bonds]) in CASES {
        let first = probe(&oracle, &functions, file, solve, steps);
        eprintln!("{file}: the first different points are {first:?}\n");
        let expected = FirstDifferent {
            lists: lists.map(str::to_owned),
            bonds: bonds.map(str::to_owned),
        };
        assert_eq!(first, expected, "{file}: the first different points moved");
    }
}

/// The first solve of `o4_concentric_radius` on the two libraries: after the public call, the lists and the bonds
/// agree. After `resolve_geometries`, the support 13 of the set is passive on the circle 2 (the counts [1, 2] and the
/// bonds [10, 13]). The compute of the set ends with `restore_graph` (0x912040), which makes the support active again
/// and puts it at the head: the counts [2, 2] and the bonds [13, 10]. The probe of `the_lists_inside_the_last_solve`
/// stops before the compute, thus that test does not have this case.
#[test]
fn the_compute_of_the_set_activates_its_support_again() {
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    let full = cut(&scenario("o4_concentric_radius"), 3);
    let original = original_end(&oracle, &full);
    let port = port_end(&full);
    assert_eq!(original, port, "the lists after the first solve are different");
    let circle_2 = original[0]
        .bonds
        .iter()
        .find(|b| b.g == 2)
        .expect("the bonds of the circle 2");
    assert_eq!((circle_2.counts, circle_2.d_nodes.clone()), ([2, 2], vec![13, 10]));
}

/// The original side of a node probe: the result, the facts, and the lists.
type OriginalProbe = (bool, SplitFacts, Vec<PartitionLists>);

/// After `prepare_for_resolve` of the first solve of `file` (the step `solve - 1`), do one step on the g node `id` of
/// the first partition, on the two libraries: `DCM2_g_node::resolve(R, U, D)` (0x90f230), or only `split_radius(U,
/// D)` (0x902ac0) with `split_only`. Return the original side, then the result and the lists of the port.
fn node_probe(
    oracle: &Oracle,
    functions: &PartitionSteps,
    (file, solve, id): (&str, usize, u32),
    split_only: bool,
) -> (OriginalProbe, (bool, Vec<PartitionLists>)) {
    let before = cut(&scenario(file), solve - 1);
    let (_, original) = Runner::original(oracle)
        .run_with(&before, |hook| {
            let ids = id_map(hook, &before);
            let ds = hook.ds().cast::<c_void>();
            let g = std::ptr::with_exposed_provenance_mut(hook.node(id).expect("the g node of the original").addr());
            // SAFETY: the system, its partitions, and the node are active during the hook.
            unsafe {
                functions.partition(ds);
                for p in stack(&original_partitions(ds)) {
                    assert!(functions.prepare(p, 6, false));
                    assert!(functions.prepare_for_resolve(p));
                }
                let p = original_partitions(ds)[0];
                let ok = if split_only {
                    functions.split_radius(p, g);
                    true
                } else {
                    functions.resolve_node(p, g)
                };
                let facts = functions.split_facts(p, g);
                let lists = original_system_lists(ds, |node| ids.get(&node.addr()).copied());
                functions.prepare_for_delete(ds);
                (ok, facts, lists)
            }
        })
        .expect("run the scenario on the original");
    eprintln!("{file} {id}: original {} {:?}", original.0, original.1);
    let (run, port) = PortRunner
        .run_with(&before, |system| {
            system.partition();
            for p in stack(&system.partition_list) {
                assert!(system.prepare(p, 6, false));
                assert!(system.prepare_for_resolve(p, &[]));
            }
            let p = system.partition_list[0];
            let g = port_g_node(system, id).expect("the g node of the port");
            let unknown = system.partitions[p].unknown;
            let ok = if split_only {
                system.split_radius(p, g, unknown);
                true
            } else {
                system.resolve_node(p, g, unknown)
            };
            // The head of the resolved list as `SplitFacts::resolved_set_head`: a set, the geometry type, the set type.
            let head = system.g_lists[system.partitions[p].resolved].head().map(|h| {
                let set = system.g_nodes[h].set.as_deref();
                (set.is_some(), system.geometry(h).kind.0, set.map_or(-1, |s| s.set_type))
            });
            assert!(
                split_only || head == original.1.resolved_set_head,
                "the head of the resolved list: port {head:?}"
            );
            (ok, port_read(system))
        })
        .expect("run the scenario on the port");
    (
        original,
        port.unwrap_or_else(|| panic!("the port stopped: {:?}", run.stop)),
    )
}

/// After `prepare_for_resolve` of the first solve of `file` (the step `solve - 1`), make the `DCM2_resolving_util`
/// of the g node `id` on the two libraries: the constructor, `stack_active`, and `count_active` (step 14 of
/// `resolvable`, 0x90a110). The result is the counts of the original, then the counts of the port. Then the original
/// also gives R(x) of the node (the code and the set bond type +292), and `resolvable_as_set_member` (0x901050) for
/// the set bond types 0 to 3.
fn util_probe(oracle: &Oracle, (file, solve, id): (&str, usize, u32)) -> UtilProbe {
    let functions = PartitionSteps::load(oracle).expect("find the partition steps of the original");
    let util = UtilCalls::load(oracle).expect("find the util functions of the original");
    let before = cut(&scenario(file), solve - 1);
    let (_, original) = Runner::original(oracle)
        .run_with(&before, |hook| {
            let ds = hook.ds().cast::<c_void>();
            let g = std::ptr::with_exposed_provenance_mut(hook.node(id).expect("the g node of the original").addr());
            // SAFETY: the system, its partitions, and the node are active during the hook.
            unsafe {
                functions.partition(ds);
                for p in stack(&original_partitions(ds)) {
                    assert!(functions.prepare(p, 6, false));
                    assert!(functions.prepare_for_resolve(p));
                }
                let out = (util.counts(g), util.as_set_member(g), util.resolvable_code(g));
                functions.prepare_for_delete(ds);
                out
            }
        })
        .expect("run the scenario on the original");
    let (original, members, code) = original;
    let (run, port) = PortRunner
        .run_with(&before, |system| {
            system.partition();
            for p in stack(&system.partition_list) {
                assert!(system.prepare(p, 6, false));
                assert!(system.prepare_for_resolve(p, &[]));
            }
            let g = port_g_node(system, id).expect("the g node of the port");
            let counts = port_util_counts(system, g);
            let members = [0, 1, 2, 3].map(|kind| system.resolvable_as_set_member(g, kind));
            let code = system.resolvable_code(g);
            (counts, members, (code, system.g_nodes[g].set_bond_type))
        })
        .expect("run the scenario on the port");
    let (port, port_members, port_code) = port.unwrap_or_else(|| panic!("the port stopped: {:?}", run.stop));
    UtilProbe {
        original,
        port,
        code,
        members,
        port_code,
        port_members,
    }
}

/// The result of [`util_probe`].
struct UtilProbe {
    /// The util counts of the original
    original: UtilCounts,
    /// The util counts of the port
    port: UtilCounts,
    /// R(x) of the original: the code and the set bond type (+292)
    code: (i32, i32),
    /// `resolvable_as_set_member(kind, null)` of the original for the kinds 0 to 3
    members: [bool; 4],
    /// R(x) of the port and its set bond type
    port_code: (i32, i32),
    /// `resolvable_as_set_member` of the port for the kinds 0 to 3
    port_members: [bool; 4],
}

/// The counts of `DCM2_resolving_util` (notes section 108.2) of the nodes of `o4_concentric_radius` and
/// `o4_tangent_circles` agree directly after `prepare_for_resolve`.
///
/// The test also compares R(x) and `resolvable_as_set_member` of the two libraries. For circle 2 of the two files, the
/// type 0 gives `true`. Thus `resolvable_within_set` (0x9014c0) calls `check_set_resolvable` (0x900300) for circle 2,
/// also with no alt. That function finds a set for circle 2 of `o4_concentric_radius` (the code 6 and the set bond
/// type 0), and no set for circle 2 of `o4_tangent_circles` (the member point 4 is fixed).
#[test]
fn the_util_counts_of_the_circles() {
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    let all = [true; 4];
    for (probe, code, members) in [
        (("o4_concentric_radius", 3, 1), (4, 5), [false, true, false, true]),
        (("o4_concentric_radius", 3, 2), (6, 0), all),
        (("o4_concentric_radius", 3, 3), (0, 5), all),
        (("o4_tangent_circles", 4, 2), (0, 5), [true, false, true, false]),
        (("o4_tangent_circles", 4, 3), (4, 5), all),
        (("o4_tangent_circles", 4, 4), (0, 5), all),
    ] {
        let p = util_probe(&oracle, probe);
        eprintln!(
            "{probe:?}: R {:?}, members {:?}\n  original {:?}\n  port     {:?}",
            p.code, p.members, p.original, p.port
        );
        assert_eq!(p.original, p.port, "the util counts of {probe:?}");
        assert_eq!(
            (p.code, p.members),
            (code, members),
            "R(x) of the original for {probe:?}"
        );
        assert_eq!(
            (p.port_code, p.port_members),
            (p.code, p.members),
            "R(x) of the port for {probe:?}"
        );
    }
}

/// Print a node probe of the two libraries.
fn print_probe(name: &str, (ok, facts, original): &OriginalProbe, (port_ok, port): &(bool, Vec<PartitionLists>)) {
    eprintln!("{name}: original {ok} {facts:?}, port {port_ok}");
    for (index, (x, y)) in original.iter().zip(port).enumerate() {
        eprintln!("  P{index} original {x}\n  P{index} port     {y}");
    }
}

/// `split_radius` (0x902ac0) alone on the circle 2 of `o4_concentric_radius`, directly after `prepare_for_resolve`:
/// the lists and the bonds of the two libraries agree. The split child (no scenario id) is at the head of the unknown
/// list with the bonds [CONCENTRIC, 10], and the circle keeps [CONCENTRIC, 13]. The new CONCENTRIC is the one node of
/// the system dimension list.
#[test]
fn split_radius_alone_agrees_with_the_original() {
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    let functions = PartitionSteps::load(&oracle).expect("find the partition steps of the original");
    let (original, port) = node_probe(&oracle, &functions, ("o4_concentric_radius", 3, 2), true);
    print_probe("split_radius", &original, &port);
    assert_eq!(original.1.system_dimensions, 1);
    assert_eq!(original.2, port.1);
}

/// `DCM2_g_node::resolve` (0x90f230) of the circle 2 of `o4_concentric_radius`, directly after `prepare_for_resolve`.
///
/// Measured on the original: `resolvable` gives the code 6 (+288), thus `resolve_set` runs and no split occurs. The
/// result is `true`. The resolved list holds one node with no scenario id that is not a `DCM2_radius_g_node`, with an
/// empty bond list. The circle 2 stays in the unknown list with the bonds [10, 13] and the counts [1, 2]. The system
/// dimension list is empty.
///
/// The node at the head of the resolved list is a `DCM2_resolved_set` (0x230 bytes) with the geometry type 23 (no
/// geometry) and the set type 1 (+544, a rigid set). `DCM2_g_node::resolve_set` (0x90f160) makes it.
///
/// The counts of the util agree (`the_util_counts_of_the_circles`): C is 2, thus the label TWO of the tree of
/// `resolvable` goes to POINT and WITHIN, where `check_set_resolvable` (0x900300) finds the set {2, 1}. The port makes
/// the same resolved set: the test also compares the head of the resolved list.
#[test]
fn the_resolve_of_the_concentric_circle() {
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    let functions = PartitionSteps::load(&oracle).expect("find the partition steps of the original");
    let (original, port) = node_probe(&oracle, &functions, ("o4_concentric_radius", 3, 2), false);
    print_probe("resolve", &original, &port);
    assert_eq!((original.0, original.2), port);
}

/// The lists and the bond lists of `lines_and_circle` agree after each step around its two erases (task S.5): the
/// erase of the distance 14 (step 17), the solve after it, the add of the distance again and its solve, and the erase
/// of the point 4 with its two d nodes (step 25) and its solve.
#[test]
fn the_lists_around_the_erases() {
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    for n in [18, 19, 22, 23, 26, 27] {
        let s = cut(&scenario("lines_and_circle"), n);
        let (original, port) = (original_end(&oracle, &s), port_end(&s));
        assert_eq!(original, port, "the lists after {n} steps of lines_and_circle");
    }
}
