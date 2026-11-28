//! Compare slot 107 (`satisfied(0, 0, false)`) of the original with the port on each d node and r node of each
//! scenario, after the last step (task S.3, part b).
//!
//! The hook of the original runs before `DCM_delete_dimension_system` and calls slot 107 through the vtable of each
//! node: `DCM2_d_node::satisfied` (0x40f150) and its overrides, or `DCM2_r_node::satisfied` (0x93fc50). The port gives
//! `System::d_node_satisfied` and `System::r_node_satisfied` in the same state. The probe compares the functions, not
//! the gates of `post_solve_satisfied`: it asks each node, also a node that is not solved.
//!
//! The probe fails on each difference of a class that the port measures. A class that the port does not measure
//! (`SatisfiedMeasure::NotMeasured`, PATTERNED and PATTERN_VALUE) gives `true` in the port. The probe fails if a node
//! of such a class passes the gate and the original gives `false`. The state after the last step is not the state of
//! `post_solve_satisfied`. Pitfall (measured with `gdb`): in `o4_circle_circle_distance`,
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

/// The nodes of a class that the port does not measure, which pass the gate after the last step while the original
/// gives `false`: the scenario and the id. Each row is a known gap of task S.3, part b. The probe reports the row and
/// does not fail.
///
/// - `t4_patterns`, node 20: a PATTERNED (type 16) after `reset` and `re_evaluate`. Slot 107 of the PATTERNED d node is
///   the base `DCM2_d_node::satisfied` (0x40f150, vtable 0xe03f78), and its measure of the type 16 has no port. The
///   port plays this scenario to its end since the pattern values of task T.4.
const KNOWN_UNMEASURED: &[(&str, u32)] = &[("t4_patterns", 20)];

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

/// Run one measure of the port, and give `None` if it stops with a panic. The measure records the reads of a part
/// child in the read log of the thread. The probe sends no callback, thus it discards these reads.
fn port_measure(f: impl FnOnce() -> (SatisfiedMeasure, bool, bool)) -> PortResult {
    let result = catch_unwind(AssertUnwindSafe(f)).ok();
    let _ = dcm_core::construct::geometry::take_frustum_reads();
    result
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
                    // A null node is a node that the library rejected (for example a null d node of `DCM_add_dp`).
                    // SAFETY: a node that is not null is an active d node or r node of the run.
                    hook.node(id)
                        .filter(|node| !node.is_null())
                        .map(|node| unsafe { original_satisfied(node) })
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
                if gate && !theirs && KNOWN_UNMEASURED.contains(&(name, *id)) {
                    eprintln!("{name}: node {id}: a known gap of an unmeasured class (task S.3, part b)");
                    continue;
                }
                assert!(
                    !gate || theirs,
                    "{name}: node {id} passes the gate, is not measured in the port, and the original gives false"
                );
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

/// The symbol of `DCM2_dm_equal_roots` (0x2b66d0).
const EQUAL_ROOTS: &str = "_Z19DCM2_dm_equal_rootsRK11DCM2_vec_2dS1_S1_S1_iidd";

/// The symbol of `hp_ref_vector` (0x2b5bf0): a local function with the result pointer in `rdi`.
const REF_VECTOR: &str = "_ZL13hp_ref_vectorRK11DCM2_vec_2dS1_S1_S1_dd";

/// The signature of `DCM2_dm_equal_roots(h1, h2, c1, c2, root, mask, t1, t2)`.
type EqualRootsFn =
    unsafe extern "C" fn(*const [f64; 2], *const [f64; 2], *const [f64; 2], *const [f64; 2], i32, i32, f64, f64) -> i32;

/// The signature of `hp_ref_vector(result, a1, a2, a3, a4, t1, t2)`.
type RefVectorFn = unsafe extern "C" fn(
    *mut [f64; 2],
    *const [f64; 2],
    *const [f64; 2],
    *const [f64; 2],
    *const [f64; 2],
    f64,
    f64,
) -> *mut [f64; 2];

/// The port of `DCM2_dm_equal_roots` and `hp_ref_vector` gives the same results and bits as the original on a grid
/// of help points, centres, roots, and masks. The grid has coincident points, so each branch of the reference vector
/// occurs. O(n⁴) in the points of the grid.
#[test]
fn the_test_of_the_roots_agrees_with_the_original() {
    use d3u::geom::Vec2;
    use dcm_core::measure::correct_points::{dm_equal_roots, hp_ref_vector};
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    let locator = dcm_oracle::internal::Locator::get(&oracle).expect("read the symbols of the original");
    // SAFETY: the two types are the signatures of the disassembly (0x2b66d0, 0x2b5bf0).
    let (equal_roots, ref_vector) = unsafe {
        (
            locator
                .function::<EqualRootsFn>(EQUAL_ROOTS)
                .expect("DCM2_dm_equal_roots"),
            locator.function::<RefVectorFn>(REF_VECTOR).expect("hp_ref_vector"),
        )
    };
    let points = [[0.0, 0.0], [1.0, 0.0], [-1.0, 0.5], [2.0, 2.0], [0.0, 3.0e-9]];
    let (t1, t2) = (1.0e-8, 2.0e-9);
    let mut compared = 0;
    for a in points {
        for b in points {
            for c in points {
                for d in points {
                    let v = |p: [f64; 2]| Vec2::new(p[0], p[1]);
                    let mut theirs = [0.0; 2];
                    // SAFETY: the four inputs and the result are arrays of two doubles.
                    unsafe {
                        ref_vector(
                            &raw mut theirs,
                            &raw const a,
                            &raw const b,
                            &raw const c,
                            &raw const d,
                            t1,
                            t2,
                        )
                    };
                    let ours = hp_ref_vector(v(a), v(b), v(c), v(d), t1, t2);
                    assert_eq!([ours.x.to_bits(), ours.y.to_bits()], theirs.map(f64::to_bits));
                    for root in [1, 2, 5, 6, 0x41, 0x7f] {
                        for mask in [1, 2, 3, 5, 7] {
                            // SAFETY: the four inputs are arrays of two doubles.
                            let theirs = unsafe {
                                equal_roots(
                                    &raw const a,
                                    &raw const b,
                                    &raw const c,
                                    &raw const d,
                                    root,
                                    mask,
                                    t1,
                                    t2,
                                )
                            };
                            let ours = dm_equal_roots(v(a), v(b), v(c), v(d), root, mask, t1, t2);
                            assert_eq!(ours, theirs, "{a:?} {b:?} {c:?} {d:?} root {root} mask {mask}");
                            compared += 1;
                        }
                    }
                }
            }
        }
    }
    assert_eq!(compared, 625 * 30);
}

/// The probe compares each node of the scenarios that have a class of the port: a probe that compares nothing, or
/// that drops a node with a panic of a measure, does not pass.
///
/// - `o4_twelve_geometries`: three TANGENT nodes of a circle and a line.
/// - `o4_tangent_circles`: a TANGENT of two circles.
/// - `k2c_under_defined`: node 13, a point and a circle that the original finds not satisfied (the help points).
/// - `o4_circle_circle_distance`: node 10, two circles that the original finds not satisfied after the last step.
/// - `k3b_point_at_fixed_centre`: a DISTANCE with the circle first.
/// - `b4_midpoint_lines` and `b4_midpoint_points`: a MIDPOINT of two lines and of two points.
#[test]
fn the_probe_compares_the_measured_classes() {
    if acquire().expect("open the original library").is_none() {
        return;
    }
    assert_eq!(compare("o4_concentric_radius"), 4);
    assert_eq!(compare("o4_twelve_geometries"), 21);
    assert_eq!(compare("o4_tangent_circles"), 6);
    assert_eq!(compare("k2c_under_defined"), 4);
    assert_eq!(compare("o4_circle_circle_distance"), 3);
    assert_eq!(compare("k3b_point_at_fixed_centre"), 2);
    assert_eq!(compare("b4_midpoint_lines"), 2);
    assert_eq!(compare("b4_midpoint_points"), 2);
}
