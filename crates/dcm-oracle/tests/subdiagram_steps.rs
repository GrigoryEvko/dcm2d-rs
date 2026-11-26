//! Do the steps of `DCM2_subdiagram::resolvable` (0xaca400) one at a time on the original and on the port, and
//! compare the subdiagram after each step (task N.3).
//!
//! Each probe plays the steps of a numeric scenario before its first `re_evaluate`. Then it does `partition`,
//! `prepare(6)`, and `prepare_for_resolve` on each partition, as the first solve does. At that point `resolve_more`
//! gives the head of the unknown list to `seek_numerical` (the line 2 in the two scenarios). The probe makes a
//! subdiagram with that seed (`DCM2_subdiagram(system, seed, false)`, 0xabd7d0) and does the steps.
//!
//! The probe of the original does not call the destructor of the subdiagram. The memory of the subdiagram stays
//! allocated until the process stops.
//!
//! The port can panic with "safe_delete of a partition with g nodes" in the delete after a probe, as in
//! `tests/lists.rs`. The run of the port catches the panic, and the test ignores it.

use std::alloc::{Layout, alloc_zeroed};
use std::collections::HashMap;
use std::ffi::c_void;
use std::path::Path;

use dcm_core::numeric::subdiagram::Subdiagram;
use dcm_core::system::System;
use dcm_oracle::internal::Locator;
use dcm_oracle::lists::{PartitionSteps, original_lists, original_partitions};
use dcm_oracle::model::app_id;
use dcm_oracle::port::{PortApp, PortRunner};
use dcm_oracle::{Runner, Scenario, acquire};

/// The size of a `DCM2_subdiagram` (the `operator new` of `seek_numerical`, 0x648f90).
const SUBDIAGRAM_SIZE: usize = 0xE58;

/// The scenario id of the seed: the line 2.
const SEED: u32 = 2;

/// `DCM2_subdiagram::DCM2_subdiagram(DCM2_idimension_system *, DCM2_g_node *, bool)`
const CONSTRUCTOR: &str = "_ZN15DCM2_subdiagramC1EP22DCM2_idimension_systemP11DCM2_g_nodeb";

/// `DCM2_subdiagram::collect_members(stack<DCM2_h_node *, 128> *)` (slot 96)
const COLLECT_MEMBERS: &str =
    "_ZN15DCM2_subdiagram15collect_membersEPN6DCubed4dcm26d3_stl2v12X15stackIP11DCM2_h_nodeLm128EEE";

/// The scenarios of the probes.
const SCENARIOS: [&str; 2] = ["n3_angle_lines_numerical", "n3_angle_lines_numerical_free"];

/// Read a value of type `T` at `base + offset`.
///
/// # Safety
///
/// `base + offset` must be readable for `T`.
unsafe fn read<T: Copy>(base: *const u8, offset: usize) -> T {
    // SAFETY: the caller guarantees the field.
    unsafe { base.add(offset).cast::<T>().read_unaligned() }
}

/// The members of a subdiagram, as scenario ids in the order of the arrays.
#[derive(Clone, PartialEq, Eq, Debug)]
struct Members {
    /// The g records (+48, +56)
    g: Vec<u32>,
    /// The v records (+64, +72)
    v: Vec<u32>,
    /// The records of the unmovable neighbours (+80, +88)
    fixed: Vec<u32>,
    /// The number of renormalised d nodes (+96)
    renormalised: usize,
}

/// Read a scenario file, cut after the steps before its first `re_evaluate`.
fn scenario(file: &str) -> Scenario {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join(format!("scenarios/{file}.json"));
    let mut scenario = Scenario::read(&path).expect("read the scenario");
    let solve = scenario
        .steps
        .iter()
        .position(|step| format!("{step:?}").contains("ReEvaluate"))
        .expect("the scenario has a re_evaluate");
    scenario.steps.truncate(solve);
    scenario
}

/// Read the members of a subdiagram of the original. O(n).
///
/// # Safety
///
/// `s` must be a constructed subdiagram, and each node pointer must be in `ids` or be a node of the system.
unsafe fn original_members(s: *const u8, ids: &HashMap<usize, u32>) -> Members {
    let records = |count: usize, array: usize, size: usize, at: usize| -> Vec<u32> {
        // SAFETY: the caller guarantees the subdiagram. The count and the array come from it.
        unsafe {
            let n = usize::try_from(read::<i32>(s, count)).unwrap_or(0);
            let a: *const u8 = read(s, array);
            (0..n)
                .map(|i| ids.get(&read::<usize>(a, size * i + at)).copied().unwrap_or(0))
                .collect()
        }
    };
    Members {
        g: records(48, 56, 144, 128),
        v: records(64, 72, 88, 0),
        fixed: records(80, 88, 144, 128),
        // SAFETY: the caller guarantees the subdiagram.
        renormalised: usize::try_from(unsafe { read::<i32>(s, 96) }).unwrap_or(0),
    }
}

/// Make the subdiagram of the original after the pre-resolve stage of `file`, call `steps` with it, and return the
/// result. `None` if the original is not available.
fn original_probe<R>(file: &str, steps: impl FnOnce(&Locator, *mut u8, &HashMap<usize, u32>) -> R) -> Option<R> {
    let oracle = acquire().expect("open the original library")?;
    let functions = PartitionSteps::load(&oracle).expect("find the partition steps of the original");
    let locator = Locator::get(&oracle).expect("read the symbols of the original");
    let scenario = scenario(file);
    let (_, out) = Runner::original(&oracle)
        .run_with(&scenario, |hook| {
            let ids: HashMap<usize, u32> = scenario
                .geometry
                .iter()
                .map(|g| g.id)
                .chain(scenario.dimensions.iter().map(|d| d.id))
                .filter_map(|id| hook.node(id).map(|node| (node.addr(), id)))
                .collect();
            let ds = hook.ds().cast::<c_void>();
            let seed = hook.node(SEED).expect("the seed node");
            // SAFETY: the system and its run are active during the hook. The signatures come from the decompiled
            // text. The subdiagram has the size and the alignment of the `operator new` of `seek_numerical`.
            unsafe {
                assert!(functions.partition(ds));
                // The stack order of the partitions: from the tail to the head.
                let partitions: Vec<*mut c_void> = original_partitions(ds).into_iter().rev().collect();
                for &p in &partitions {
                    assert!(functions.prepare(p, 6, false));
                    assert!(functions.prepare_for_resolve(p));
                }
                let id_of = |node: *const c_void| ids.get(&node.addr()).copied();
                let p = partitions
                    .into_iter()
                    .find(|&p| original_lists(p, id_of).unknown.contains(&SEED))
                    .expect("a partition holds the seed");
                let s = alloc_zeroed(Layout::from_size_align(SUBDIAGRAM_SIZE, 16).expect("a layout"));
                let constructor: unsafe extern "C" fn(*mut u8, *mut c_void, *mut c_void, bool) =
                    locator.function(CONSTRUCTOR).expect("the constructor");
                constructor(s, p, seed, false);
                steps(locator, s, &ids)
            }
        })
        .expect("run the scenario on the original");
    Some(out)
}

/// Make the subdiagram of the port after the pre-resolve stage of `file`, and call `steps` with it.
fn port_probe<R>(file: &str, steps: impl FnOnce(&mut System<PortApp>, &mut Subdiagram) -> R) -> R {
    let scenario = scenario(file);
    let (run, out) = PortRunner
        .run_with(&scenario, |system| {
            system.partition();
            let partitions: Vec<_> = system.partition_list.iter().rev().copied().collect();
            for p in partitions {
                assert!(system.prepare(p, 6, false));
                assert!(system.prepare_for_resolve(p, &[]));
            }
            let seed = system
                .g_nodes
                .iter()
                .find(|(_, g)| app_id(std::ptr::without_provenance(g.geometry.app.addr())) == Some(SEED))
                .map(|(id, _)| id)
                .expect("the seed node");
            let mut s = Subdiagram::new(seed, false);
            steps(system, &mut s)
        })
        .expect("run the scenario on the port");
    out.unwrap_or_else(|| panic!("the port stopped: {:?}", run.stop))
}

/// Return the members of a subdiagram of the port as scenario ids. O(n).
fn port_members(system: &System<PortApp>, s: &Subdiagram) -> Members {
    let g_id = |g| app_id(std::ptr::without_provenance(system.g_nodes[g].geometry.app.addr())).unwrap_or(0);
    let d_id = |d| app_id(std::ptr::without_provenance(system.d_nodes[d].app.addr())).unwrap_or(0);
    Members {
        g: s.g.iter().map(|r| g_id(r.node)).collect(),
        v: s.v.iter().map(|r| d_id(r.node)).collect(),
        fixed: s.fixed.iter().map(|r| g_id(r.node)).collect(),
        renormalised: s.renormalised.len(),
    }
}

/// `collect_members` (0xabdff0) of the port gives the arrays of the original.
///
/// The scenario `o4_angle_lines` has the model of `n3_angle_lines_numerical` without the backdoor. Thus the walk stops
/// at each fixed node, and it does not get to the constraint 13.
#[test]
fn collect_members_agrees() {
    for file in SCENARIOS.into_iter().chain(["o4_angle_lines"]) {
        let Some(original) = original_probe(file, |locator, s, ids| {
            // SAFETY: the subdiagram is constructed, and the signature comes from the decompiled text.
            unsafe {
                let collect: unsafe extern "C" fn(*mut u8, *mut c_void) =
                    locator.function(COLLECT_MEMBERS).expect("collect_members");
                collect(s, std::ptr::null_mut());
                // `g_hit` (0x26dd50) of a fixed node returns the byte +237 of the object at +64 of the node. That
                // object is the manager globals (+8 of the subdiagram), thus the byte is the backdoor `all_numerical`.
                let seed: *const u8 = read(s, 40);
                assert_eq!(read::<usize>(seed, 64), read::<usize>(s, 8));
                original_members(s, ids)
            }
        }) else {
            return;
        };
        let port = port_probe(file, |system, s| {
            system.collect_members(s);
            port_members(system, s)
        });
        eprintln!("{file}: original {original:?}\n{file}: port     {port:?}");
        assert_eq!(port, expected_port(file, original), "{file}: the members are different");
    }
}

/// `DCM2_subdiagram::estimate_size()`
const ESTIMATE_SIZE: &str = "_ZN15DCM2_subdiagram13estimate_sizeEv";

/// The sizes of a subdiagram as bits: S (+240), S_o (+248), +264, the centre (+288, +296), and the five derivative
/// scales (+400 to +432). Then the byte +192.
type SizeBits = ([u64; 10], bool);

/// `estimate_size` (0xac2a30) of the port gives the sizes, the centre, and the scales of the original, after
/// `collect_members` and with the diagnostic mode of `resolvable` (+177).
#[test]
fn estimate_size_agrees() {
    for file in SCENARIOS {
        let Some(original) = original_probe(file, |locator, s, _| {
            // SAFETY: the subdiagram is constructed, and the signatures come from the decompiled text.
            unsafe {
                let collect: unsafe extern "C" fn(*mut u8, *mut c_void) =
                    locator.function(COLLECT_MEMBERS).expect("collect_members");
                let estimate: unsafe extern "C" fn(*mut u8) = locator.function(ESTIMATE_SIZE).expect("estimate_size");
                collect(s, std::ptr::null_mut());
                s.add(177).write(1);
                estimate(s);
                let bits: SizeBits = (
                    [240, 248, 264, 288, 296, 400, 408, 416, 424, 432].map(|o| read::<u64>(s, o)),
                    read::<u8>(s, 192) != 0,
                );
                bits
            }
        }) else {
            return;
        };
        let port: SizeBits = port_probe(file, |system, s| {
            s.diagnostic = true;
            system.collect_members(s);
            system.estimate_size(s);
            let size = s.size.expect("the sizes");
            let d = s.scales.scales;
            (
                [
                    size.size,
                    size.size_origin,
                    size.box_side,
                    size.centre.x,
                    size.centre.y,
                    d[0],
                    d[1],
                    d[2],
                    d[3],
                    d[4],
                ]
                .map(f64::to_bits),
                s.flag_192,
            )
        });
        eprintln!("{file}: original {original:x?}\n{file}: port     {port:x?}");
        assert_eq!(port, original, "{file}: the sizes are different");
    }
}

/// `DCM2_subdiagram::process_members(stack<DCM2_d_node *, 128> *)`
const PROCESS_MEMBERS: &str =
    "_ZN15DCM2_subdiagram15process_membersEPN6DCubed4dcm26d3_stl2v12X15stackIP11DCM2_d_nodeLm128EEE";

/// `DCM2_subdiagram::not_resolvable()`
const NOT_RESOLVABLE: &str = "_ZN15DCM2_subdiagram14not_resolvableEv";

/// The vtable of `DCM2_g_node` in a node: the symbol 0xe0cb08 and 16. The port resolves the slots of
/// `not_resolvable` in this vtable.
const G_NODE_VTABLE: usize = 0xe0cb18;

/// The vtable of `DCM2_d_node` in a node: the symbol 0xdb7580 and 16.
const D_NODE_VTABLE: usize = 0xdb7590;

/// Do the steps of `resolvable` (0xaca400) before `not_resolvable` on the subdiagram `s` of the original: the
/// diagnostic mode (+177), the parameter bytes 2 and 0 (+374 and +375, 1 in the two scenarios), `collect_members`,
/// `process_members`, and the clear of +357.
///
/// # Safety
///
/// `s` must be a constructed subdiagram of the original.
unsafe fn original_first_steps(locator: &Locator, s: *mut u8) {
    // SAFETY: the subdiagram is constructed, and the signatures come from the decompiled text.
    unsafe {
        let collect: unsafe extern "C" fn(*mut u8, *mut c_void) =
            locator.function(COLLECT_MEMBERS).expect("collect_members");
        let process: unsafe extern "C" fn(*mut u8, *mut c_void) =
            locator.function(PROCESS_MEMBERS).expect("process_members");
        s.add(177).write(1);
        s.add(374).write(1);
        s.add(375).write(1);
        collect(s, std::ptr::null_mut());
        process(s, std::ptr::null_mut());
        s.add(357).write(0);
    }
}

/// Do the steps of [`original_first_steps`] on the port.
fn port_first_steps(system: &System<PortApp>, s: &mut Subdiagram) {
    s.diagnostic = true;
    s.params_374 = true;
    s.params_375 = true;
    system.collect_members(s);
    s.flag_357 = system.process_members(s);
    s.flag_357 = false;
}

/// `not_resolvable` (0xab9bb0) of the port gives the result and the minimum byte (+356) of the original. The seed g
/// node and the first v record have the vtables in which the port resolves the slots.
#[test]
fn not_resolvable_agrees() {
    for file in SCENARIOS {
        let Some(original) = original_probe(file, |locator, s, _| {
            // SAFETY: the subdiagram is constructed, and the signatures come from the decompiled text.
            unsafe {
                original_first_steps(locator, s);
                let base = locator.at(0);
                let seed: *const u8 = read(s, 40);
                assert_eq!(read::<usize>(seed, 0) - base, G_NODE_VTABLE);
                let d: *const u8 = read(read::<*const u8>(s, 72), 0);
                assert_eq!(read::<usize>(d, 0) - base, D_NODE_VTABLE);
                let not_resolvable: unsafe extern "C" fn(*mut u8) -> u8 =
                    locator.function(NOT_RESOLVABLE).expect("not_resolvable");
                let result = not_resolvable(s) != 0;
                (result, read::<u8>(s, 356) != 0)
            }
        }) else {
            return;
        };
        let port = port_probe(file, |system, s| {
            port_first_steps(system, s);
            (system.not_resolvable(s), s.minimum)
        });
        eprintln!("{file}: original {original:?}, port {port:?}");
        assert_eq!(port, original, "{file}: not_resolvable is different");
    }
}

/// `DCM2_subdiagram::regenerate_required_parametrics()`
const REGENERATE_REQUIRED_PARAMETRICS: &str = "_ZN15DCM2_subdiagram31regenerate_required_parametricsEv";

/// `DCM2_subdiagram::re_order_nodes()`
const RE_ORDER_NODES: &str = "_ZN15DCM2_subdiagram14re_order_nodesEv";

/// `DCM2_subdiagram::store_transform_substitutions()`
const STORE_TRANSFORM_SUBSTITUTIONS: &str = "_ZN15DCM2_subdiagram29store_transform_substitutionsEv";

/// `DCM2_g_node::numerically_singular(DCM2_subdiagram const *)`
const NUMERICALLY_SINGULAR: &str = "_ZN11DCM2_g_node20numerically_singularEPK15DCM2_subdiagram";

/// `DCM2_subdiagram::move_help_points(bool)`
const MOVE_HELP_POINTS: &str = "_ZN15DCM2_subdiagram16move_help_pointsEb";

/// `DCM2_subdiagram::always_solve() const`
const ALWAYS_SOLVE: &str = "_ZNK15DCM2_subdiagram12always_solveEv";

/// The facts after the steps of `resolvable` before `process_for_resolve`: the members, +144, the result of
/// `move_help_points(true)`, the result of `always_solve`, and the row statuses of each v record.
type BeforeProcess = (Members, bool, bool, bool, Vec<Vec<i32>>);

/// The steps of `resolvable` (0xaca400) from `regenerate_required_parametrics` to `always_solve` give the facts of
/// the original. In the original, the row statuses of each record come from `set_v_node` (0x74e1e0).
#[test]
fn the_steps_before_process_for_resolve_agree() {
    for file in SCENARIOS {
        let Some(original) = original_probe(file, |locator, s, ids| {
            // SAFETY: the subdiagram is constructed, and the signatures come from the decompiled text.
            unsafe {
                original_first_steps(locator, s);
                let step = |name: &str| {
                    let f: unsafe extern "C" fn(*mut u8) = locator.function(name).expect(name);
                    f(s);
                };
                let not_resolvable: unsafe extern "C" fn(*mut u8) -> u8 =
                    locator.function(NOT_RESOLVABLE).expect("not_resolvable");
                assert_eq!(not_resolvable(s), 0);
                step(REGENERATE_REQUIRED_PARAMETRICS);
                step(ESTIMATE_SIZE);
                step(RE_ORDER_NODES);
                step(STORE_TRANSFORM_SUBSTITUTIONS);
                let singular: unsafe extern "C" fn(*const u8, *const u8) -> u8 =
                    locator.function(NUMERICALLY_SINGULAR).expect("numerically_singular");
                let n = usize::try_from(read::<i32>(s, 48)).unwrap_or(0);
                let members: *const u8 = read(s, 56);
                let any_singular = (0..n).any(|i| singular(read(members, 144 * i + 128), s) != 0);
                s.add(196).cast::<i32>().write_unaligned(0);
                let move_help_points: unsafe extern "C" fn(*mut u8, bool) -> u8 =
                    locator.function(MOVE_HELP_POINTS).expect("move_help_points");
                let moved = move_help_points(s, true) != 0;
                let always_solve: unsafe extern "C" fn(*const u8) -> u8 =
                    locator.function(ALWAYS_SOLVE).expect("always_solve");
                let always = always_solve(s) != 0;
                let rows = usize::try_from(read::<i32>(s, 64)).unwrap_or(0);
                let records: *const u8 = read(s, 72);
                let statuses = (0..rows)
                    .map(|i| {
                        let record = records.add(88 * i);
                        let count = usize::try_from(read::<i32>(record, 16)).unwrap_or(0);
                        let array: *const i32 = read(record, 24);
                        (0..count).map(|k| array.add(k).read_unaligned()).collect()
                    })
                    .collect();
                let facts: BeforeProcess = (original_members(s, ids), any_singular, moved, always, statuses);
                facts
            }
        }) else {
            return;
        };
        let port: BeforeProcess = port_probe(file, |system, s| {
            port_first_steps(system, s);
            assert!(!system.not_resolvable(s));
            system.regenerate_required_parametrics(s);
            system.estimate_size(s);
            s.re_order_nodes();
            system.store_transform_substitutions(s);
            let any_singular = s.g.iter().any(|r| system.numerically_singular(r.node, s));
            let moved = system.move_help_points(s, true);
            let always = system.always_solve(s);
            let statuses = s.v.iter().map(|r| r.statuses.clone()).collect();
            (port_members(system, s), any_singular, moved, always, statuses)
        });
        eprintln!("{file}: original {original:?}\n{file}: port     {port:?}");
        let (members, ..) = &original;
        let expected = (
            expected_port(file, members.clone()),
            original.1,
            original.2,
            original.3,
            original.4.clone(),
        );
        if file == "n3_angle_lines_numerical" {
            // The port has one more v record (the constraint 13, refer to `expected_port`).
            assert_eq!(port.0, expected.0, "{file}: the members are different");
            assert_eq!((port.1, port.2, port.3), (expected.1, expected.2, expected.3), "{file}");
        } else {
            assert_eq!(port, expected, "{file}: the steps are different");
        }
    }
}

/// `DCM2_subdiagram::process_for_resolve(bool)`
const PROCESS_FOR_RESOLVE: &str = "_ZN15DCM2_subdiagram19process_for_resolveEb";

/// `DCM2_subdiagram::resolvable(double *, DCM2_sub_resolvability_parameters &, bool)`
const RESOLVABLE: &str = "_ZN15DCM2_subdiagram10resolvableEPdR33DCM2_sub_resolvability_parametersb";

/// The parameters that `seek_numerical` gives to `resolvable` in the two scenarios: `build_for_global_subdiagram(1, 0,
/// 0)` and `apply_user_options` with `analyse_unsolved`, `analyse_overdefined`, and `resolve_singular_subsystems`.
const PARAMETERS: [u8; 7] = [1, 1, 1, 0, 1, 1, 0];

/// The dwords n (+148), m (+152), s (+164), +168, and +172 of a subdiagram.
const COUNTS: [usize; 5] = [148, 152, 164, 168, 172];

/// The estimate of `resolvable` in the two scenarios: the bits of 4.943646008441448e-3
const ESTIMATE: u64 = 0x3f74_3fc9_dede_3c8c;

/// Measure `process_for_resolve` (0xac7e40) and the full `resolvable` (0xaca400) of the original. The port stops at
/// `process_for_resolve` (task N.3), thus this test compares nothing with the port. It records the facts that the
/// next steps of the port must give.
///
/// - `process_for_resolve(false)` after the steps before it: the result 1, and n = m = s = +168 = 4, +172 = 0.
/// - The full `resolvable`: the state 1, the estimate 4.943646008441448e-3, a_lin = a_ang = 10ε·S_o, the counts of
///   `process_for_resolve`, and no change of the parameters. The estimate comes from `matrix_rank` (LABEL_147).
///
/// A run under `gdb` with breakpoints on `solve_constraints` (0x765850) and `initialise_accuracies` (0x75cae0) gives
/// one call of `solve_constraints`, from `full_pre_solve` in `DCM2_subdiagram_pre_solve::execute` (0x871360), and no
/// call of `initialise_accuracies`. The start of `solve_constraints` (0x76587b) is an inline copy of
/// `initialise_accuracies`. Thus the trial branch of `resolvable` does not call `solve_constraints`.
///
/// After each of the two probes, the delete of the system stops the process with SIGSEGV in `DCM2_d_node::erase`
/// (0x414e70), also after a call of the destructor of the subdiagram. The cause is open. Thus the test is ignored, it
/// does one probe for each run, and it asserts in the probe before the delete. Select the probe with the variable
/// `PROBE` (`process` or `resolvable`) and the scenario with `PROBE_SCENARIO` (the default is the first of
/// [`SCENARIOS`]).
#[test]
#[ignore = "the delete of the system after the probe stops the process with SIGSEGV"]
fn the_original_process_for_resolve_and_resolvable() {
    let file = std::env::var("PROBE_SCENARIO").unwrap_or_else(|_| SCENARIOS[0].to_owned());
    let file = file.as_str();
    if std::env::var("PROBE").is_ok_and(|probe| probe == "process") {
        original_probe(file, |locator, s, _| {
            // SAFETY: the subdiagram is constructed, and the signatures come from the decompiled text.
            unsafe {
                original_first_steps(locator, s);
                let step = |name: &str| {
                    let f: unsafe extern "C" fn(*mut u8) = locator.function(name).expect(name);
                    f(s);
                };
                let not_resolvable: unsafe extern "C" fn(*mut u8) -> u8 =
                    locator.function(NOT_RESOLVABLE).expect("not_resolvable");
                assert_eq!(not_resolvable(s), 0);
                for name in [
                    REGENERATE_REQUIRED_PARAMETRICS,
                    ESTIMATE_SIZE,
                    RE_ORDER_NODES,
                    STORE_TRANSFORM_SUBSTITUTIONS,
                ] {
                    step(name);
                }
                s.add(196).cast::<i32>().write_unaligned(0);
                let process: unsafe extern "C" fn(*mut u8, bool) -> u8 =
                    locator.function(PROCESS_FOR_RESOLVE).expect("process_for_resolve");
                let result = process(s, PARAMETERS[6] != 0);
                let counts = COUNTS.map(|o| read::<i32>(s, o));
                eprintln!("{file}: process_for_resolve {result}, counts {counts:?}");
                assert_eq!((result, counts), (1, [4, 4, 4, 4, 0]), "{file}");
            }
        });
        return;
    }
    original_probe(file, |locator, s, _| {
        // SAFETY: the subdiagram is constructed, and the signature comes from the decompiled text. The estimate and the
        // parameters are local values that live during the call.
        unsafe {
            let resolvable: unsafe extern "C" fn(*mut u8, *mut f64, *mut u8, bool) -> i32 =
                locator.function(RESOLVABLE).expect("resolvable");
            let mut estimate = f64::NAN;
            let mut params = PARAMETERS;
            let state = resolvable(s, &raw mut estimate, params.as_mut_ptr(), true);
            let counts = COUNTS.map(|o| read::<i32>(s, o));
            let accuracies = [read::<f64>(s, 272), read::<f64>(s, 280)];
            eprintln!("{file}: resolvable {state}, estimate {estimate:e}, params {params:?}, counts {counts:?}");
            eprintln!("{file}: a_lin and a_ang {accuracies:?}, state {}", read::<i32>(s, 196));
            assert_eq!((state, read::<i32>(s, 196)), (1, 1), "{file}");
            assert_eq!(estimate.to_bits(), ESTIMATE, "{file}");
            assert_eq!(params, PARAMETERS, "{file}: the parameters are different");
            assert_eq!(counts, [4, 4, 4, 4, 0], "{file}");
            let relative: f64 = read(read::<*const u8>(s, 8), 104);
            let expected = relative * read::<f64>(s, 248);
            assert_eq!(accuracies.map(f64::to_bits), [expected.to_bits(); 2], "{file}");
        }
    });
}

/// The constraint 13 between the fixed line 1 and the fixed point 4.
const BETWEEN_FIXED: u32 = 13;

/// The members that the port gives for the members of the original. In `n3_angle_lines_numerical`, the
/// pre-resolve stage of the original makes the application coincident 13 passive (`passify_unusable_dimensions` of
/// `pre_process_constraints`, task L.3), and the port does not. Thus `d_hit` (0x26c900) of the port pushes 13 when the
/// walk goes through the fixed line 1 to the fixed point 4, before the constraint 14. This test fails when that step
/// goes into the port: then remove this difference.
fn expected_port(file: &str, mut original: Members) -> Members {
    if file == "n3_angle_lines_numerical" {
        let at = original.v.iter().position(|&d| d == 14).expect("the constraint 14");
        original.v.insert(at, BETWEEN_FIXED);
    }
    original
}
