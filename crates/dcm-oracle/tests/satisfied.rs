//! Compare slot 107 (`satisfied(0, 0, false)`) of the original with the port on each d node and r node of each
//! scenario, after the last step (task S.3, part b).
//!
//! The hook of the original runs before `DCM_delete_dimension_system` and calls slot 107 through the vtable of each
//! node: `DCM2_d_node::satisfied` (0x40f150) and its overrides, or `DCM2_r_node::satisfied` (0x93fc50). The port gives
//! `System::d_node_satisfied` and `System::r_node_satisfied` in the same state. The probe compares the functions, not
//! the gates of `post_solve_satisfied`: it asks each node, also a node that is not solved.
//!
//! A class that the port does not measure (`SatisfiedMeasure::NotMeasured`) gives `true` in the port. The probe only
//! prints a node of such a class that passes the gate and for which the original gives `false`. The state after the
//! last step is not the state of `post_solve_satisfied`. Pitfall (measured with `gdb`): in `o4_circle_circle_distance`,
//! slot 107 of the DISTANCE of two circles gives 1 at each call of `post_solve_satisfied` (0x63ba4a), but 0 after
//! the last step. A measure of the port that stops with a named panic is not compared. A scenario that the port does
//! not play to its end is not compared.

use std::ffi::c_void;
use std::panic::{AssertUnwindSafe, catch_unwind};

use dcm_core::system::satisfied::SatisfiedMeasure;
use dcm_oracle::lists::port_d_node;
use dcm_oracle::model::app_id;
use dcm_oracle::port::PortRunner;
use dcm_oracle::{Runner, Scenario, acquire};

/// The slot of `satisfied` in the vtables of the d nodes and the r nodes.
const SATISFIED_SLOT: usize = 107;

/// The public status 11 (`D_SOLVED`) of the gate of `post_solve_satisfied`.
const SOLVED: i32 = 11;

/// The signature of slot 107: `satisfied(this, DCM2_satisfied_option, int, bool)`.
type SatisfiedFn = unsafe extern "C" fn(*mut c_void, i32, i32, bool) -> u8;

/// Call slot 107 of a node of the original with the arguments of `post_solve_satisfied` (0, 0, false).
///
/// # Safety
///
/// `node` must be an active d node or r node of the run, with a vtable that has slot 107.
unsafe fn original_satisfied(node: *mut c_void) -> bool {
    // SAFETY: the first word of the node is its vtable, and the caller guarantees the node.
    unsafe {
        let vtable = node.cast::<*const usize>().read();
        let slot: SatisfiedFn = std::mem::transmute::<usize, SatisfiedFn>(vtable.add(SATISFIED_SLOT).read());
        slot(node, 0, 0, false) & 1 != 0
    }
}

/// The result of the port for one node: the measure class, the result, and `true` if the gate of
/// `post_solve_satisfied` asks the node. `None` for a measure that stops with a panic.
type PortResult = Option<(SatisfiedMeasure, bool, bool)>;

/// Run one measure of the port, and give `None` if it stops with a panic.
fn port_measure(f: impl FnOnce() -> (SatisfiedMeasure, bool, bool)) -> PortResult {
    catch_unwind(AssertUnwindSafe(f)).ok()
}

/// Play a scenario on the two libraries and compare slot 107 of each node. The result is the number of nodes that
/// the probe compares. O(n²) in the nodes (the search of the port node by id).
fn compare(name: &str) -> usize {
    let Some(oracle) = acquire().expect("open the original library") else {
        return 0;
    };
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("scenarios")
        .join(format!("{name}.json"));
    let s = Scenario::read(&path).expect("read the scenario");
    let ids: Vec<u32> = s.dimensions.iter().map(|d| d.id).collect();
    let (_, original) = Runner::original(&oracle)
        .run_with(&s, |hook| {
            ids.iter()
                .map(|&id| {
                    // SAFETY: the node is an active d node or r node of the run.
                    hook.node(id).map(|node| unsafe { original_satisfied(node) })
                })
                .collect::<Vec<_>>()
        })
        .expect("run the scenario on the original");
    let (_, port) = PortRunner
        .run_with(&s, |system| {
            let system = &*system;
            ids.iter()
                .map(|&id| -> Option<PortResult> {
                    if let Some(d) = port_d_node(system, id) {
                        return Some(port_measure(|| {
                            let gate = system.satisfied_gate(d).is_some();
                            (system.d_satisfied_measure(d), system.d_node_satisfied(d), gate)
                        }));
                    }
                    let (r, node) = system
                        .r_nodes
                        .iter()
                        .find(|(_, n)| app_id(std::ptr::without_provenance(n.app.addr())) == Some(id))?;
                    let gate = node.status == SOLVED;
                    Some(port_measure(|| {
                        (system.r_satisfied_measure(r), system.r_node_satisfied(r), gate)
                    }))
                })
                .collect::<Vec<_>>()
        })
        .expect("run the scenario on the port");
    let Some(port) = port else {
        eprintln!("{name}: the port does not play all steps, no compare");
        return 0;
    };
    let mut compared = 0;
    for ((id, theirs), ours) in ids.iter().zip(original).zip(port) {
        let (Some(theirs), Some(ours)) = (theirs, ours) else {
            continue;
        };
        match ours {
            None => eprintln!("{name}: node {id}: the measure of the port stops (original {theirs})"),
            Some((SatisfiedMeasure::Measured, result, _)) => {
                assert_eq!(result, theirs, "{name}: slot 107 of node {id}");
                compared += 1;
            }
            Some((SatisfiedMeasure::NotMeasured, _, gate)) => {
                if gate && !theirs {
                    eprintln!(
                        "{name}: node {id} passes the gate, is not measured in the port, and the original gives false"
                    );
                }
            }
        }
    }
    eprintln!("{name}: {compared} nodes compared");
    compared
}

/// Make one test for each scenario.
macro_rules! satisfied_tests {
    ($($name:ident),* $(,)?) => {
        $(
            #[test]
            fn $name() {
                let _ = compare(stringify!($name));
            }
        )*
    };
}

dcm_oracle::for_each_scenario!(satisfied_tests);

/// The probe compares the nodes of two scenarios with a circle, a radius, and lines: a probe that compares nothing
/// does not pass.
#[test]
fn the_probe_compares_the_measured_classes() {
    if acquire().expect("open the original library").is_none() {
        return;
    }
    assert_eq!(compare("o4_concentric_radius"), 4);
    assert_eq!(compare("o4_twelve_geometries"), 18);
}
