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
//! The port can panic with "safe_delete of a partition with g nodes" in the delete after a probe. The cause is the
//! state that the probe steps leave in the port. The run of the port catches the panic, and the test ignores it.

use std::collections::HashMap;
use std::ffi::c_void;
use std::path::Path;

use dcm_core::model::arena::Id;
use dcm_core::system::{Partition, System};
use dcm_oracle::lists::{
    GeometryState, PartitionLists, PartitionSteps, original_geometry_state, original_partitions, original_system_lists,
    port_g_node, port_geometry_state,
};
use dcm_oracle::port::{PortApp, PortRunner};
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
/// The difference of `r5b_point_defined` in `prepare_for_resolve` (0x64eaf0):
///
/// - The original makes one more bond at the tail of the fixed point 1 and of the fixed line 2, in the passive state.
///   Its d node has no scenario id (0). Interpretation: the between-fixed constraint of the point on the line (the
///   tests of `tests/between_fixed.rs`).
/// - The unknown list of the two libraries becomes [3, 1, 2] (the class buckets of `prune_overconstrained`).
///
/// After `resolve_geometries`, the resolved lists agree ([2, 1, 3]), and only the extra bond stays. The pre-resolve
/// stage of the port does not make that d node (the `add_equivalents` of `prune_overconstrained`, task L.3 part b).
const CASES: &[Case] = &[
    ("r5b_line_angle", 4, &EVALUATE, [None, None]),
    ("r5b_point_on_line", 5, &EVALUATE, [None, None]),
    ("k3b_fixed_order", 10, &EVALUATE, [None, None]),
    ("r5b_point_defined", 4, &RE_EVALUATE, [None, Some("ResolveGeometries")]),
    ("r5b_point_defined", 4, &PRE_RESOLVE, [None, Some("PrepareForResolve")]),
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

/// The transform state of line 3 of `r5_line_angle_distance` before and after the incremental `re_evaluate` (path
/// B).
#[test]
fn the_slots_of_the_line_around_the_incremental_re_evaluate() {
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    for steps in [5, 6, 7] {
        let (original, port) = geometry_states(&oracle, "r5_line_angle_distance", steps, 3);
        eprintln!("after {steps} steps: original\n{original}\n  port\n{port}");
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
