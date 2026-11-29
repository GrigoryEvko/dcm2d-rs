//! Do the steps of `DCM2_subdiagram::resolvable` (0xaca400) one at a time on the original and on the port, and
//! compare the subdiagram after each step (task N.3).
//!
//! Each probe plays the steps of a numeric scenario before its first `re_evaluate`. Then it does `partition`,
//! `prepare(6)`, and `prepare_for_resolve` on each partition, as the first solve does. At that point `resolve_more`
//! gives the head of the unknown list to `seek_numerical` (the line 2 in the two scenarios). The probe makes a
//! subdiagram with that seed (`DCM2_subdiagram(system, seed, false)`, 0xabd7d0) and does the steps.
//!
//! The probe of the original does not call the destructor of the subdiagram. The memory of the subdiagram stays
//! allocated until the process stops. After the steps, the probe calls `PartitionSteps::prepare_for_delete`, which
//! calls `reset(false, true, false, false)` (0x641bd0) on each partition. Thus `clean_up_nodes` (0x640850) calls slot 168 of each d node of the list +144 of the
//! partition. In the two scenarios, that list holds one coincident d node (type 6) with no scenario id and no v record
//! (+136 is null) in each partition. Without this step, the delete of the system stops with SIGSEGV in
//! `DCM2_d_node::erase` (0x414e70): `merge_all` deletes the partition and its list +144, and `erase_all` then reads
//! that deleted list through +8 of the coincident. The `reset(false, false, true, false)` of `merge` calls
//! `clean_up_nodes` only if the dword +2788 of the
//! partition is not 0, and the probe measures 0 there. The memory of the deleted list stays intact unless a new
//! allocation uses it. After `process_for_resolve`, the delete puts a `DCM2_s_node_list` at that address (measured
//! with `gdb`). The pointers that `init_numerics` writes (g node +296 and v node +136) are not the cause.
//!
//! The port can panic with "safe_delete of a partition with g nodes" in the delete after a probe, as in
//! `tests/lists.rs`. The run of the port catches the panic, and the test ignores it.

use std::alloc::{Layout, alloc_zeroed};
use std::collections::HashMap;
use std::ffi::c_void;
use std::path::Path;

use dcm_core::numeric::subdiagram::Subdiagram;
use dcm_core::system::System;
use dcm_core::system::nodes::VNode;
use dcm_oracle::internal::Locator;
use dcm_oracle::lists::{
    GeometryState, PartitionSteps, original_geometry_state, original_lists, original_partitions, port_geometry_state,
    port_lists,
};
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
/// result. `None` if the original is not available. The seed is the line 2.
fn original_probe<R>(file: &str, steps: impl FnOnce(&Locator, *mut u8, &HashMap<usize, u32>) -> R) -> Option<R> {
    original_probe_of(file, SEED, steps)
}

/// [`original_probe`] with the seed of the scenario id `seed`.
fn original_probe_of<R>(
    file: &str,
    seed_id: u32,
    steps: impl FnOnce(&Locator, *mut u8, &HashMap<usize, u32>) -> R,
) -> Option<R> {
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
            let seed = hook.node(seed_id).expect("the seed node");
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
                    .iter()
                    .copied()
                    .find(|&p| original_lists(p, id_of).unknown.contains(&seed_id))
                    .expect("a partition holds the seed");
                let s = alloc_zeroed(Layout::from_size_align(SUBDIAGRAM_SIZE, 16).expect("a layout"));
                let constructor: unsafe extern "C" fn(*mut u8, *mut c_void, *mut c_void, bool) =
                    locator.function(CONSTRUCTOR).expect("the constructor");
                constructor(s, p, seed, false);
                let out = steps(locator, s, &ids);
                // `clean_up_nodes` erases the internal d nodes before the delete (refer to the module text).
                functions.prepare_for_delete(ds);
                out
            }
        })
        .expect("run the scenario on the original");
    Some(out)
}

/// Make the subdiagram of the port after the pre-resolve stage of `file`, and call `steps` with it. The seed is the
/// line 2.
fn port_probe<R>(file: &str, steps: impl FnOnce(&mut System<PortApp>, &mut Subdiagram) -> R) -> R {
    port_probe_of(file, SEED, steps)
}

/// [`port_probe`] with the seed of the scenario id `seed_id`.
fn port_probe_of<R>(file: &str, seed_id: u32, steps: impl FnOnce(&mut System<PortApp>, &mut Subdiagram) -> R) -> R {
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
                .find(|(_, g)| {
                    app_id(std::ptr::without_provenance(system.geometries[g.geometry].app.addr())) == Some(seed_id)
                })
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
    let g_id = |g| app_id(std::ptr::without_provenance(system.geometry(g).app.addr())).unwrap_or(0);
    let v_id = |v| {
        let app = match v {
            VNode::D(d) => system.d_nodes[d].app,
            VNode::R(r) => system.r_nodes[r].app,
        };
        app_id(std::ptr::without_provenance(app.addr())).unwrap_or(0)
    };
    Members {
        g: s.g.iter().map(|r| g_id(r.node)).collect(),
        v: s.v.iter().map(|r| v_id(r.node)).collect(),
        fixed: s.fixed.iter().map(|r| g_id(r.node)).collect(),
        renormalised: s.renormalised.len(),
    }
}

/// `collect_members` (0xabdff0) of the port gives the arrays of the original.
///
/// The scenario `o4_angle_lines` has the model of `n3_angle_lines_numerical` without the backdoor. Thus the walk stops
/// at each fixed node. In the two libraries, `pre_process_constraints` makes the coincident 13 between the fixed line
/// 1 and the fixed point 4 passive, thus `d_hit` (0x26c900) does not push it.
///
/// In `o4_tangent_circles` the seed is the circle 2. `g_hit` (0x26dd50) of each circle pushes the r node of its radius
/// before the bonds. The two libraries give the members 3 and 2, the v records 12, 14, 13, 10, 15, and 11, and the
/// fixed neighbours 1 and 4.
#[test]
fn collect_members_agrees() {
    for file in SCENARIOS.into_iter().chain(["o4_angle_lines", "o4_tangent_circles"]) {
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
        assert_eq!(port, original, "{file}: the members are different");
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
            system.re_order_nodes(s);
            system.store_transform_substitutions(s);
            let any_singular = s.g.iter().any(|r| system.numerically_singular(r.node, s));
            let moved = system.move_help_points(s, true);
            let always = system.always_solve(s);
            let statuses = s.v.iter().map(|r| r.statuses.clone()).collect();
            (port_members(system, s), any_singular, moved, always, statuses)
        });
        eprintln!("{file}: original {original:?}\n{file}: port     {port:?}");
        assert_eq!(port, original, "{file}: the steps are different");
    }
}

/// A `DCM2_numeric_g` after `process_for_resolve`: the scenario id, +60, +64, the column of each component (+16),
/// the fixed type of each component (+40), `true` for each component that the record owns (+24), and the angle scale
/// of the numeric geometry ((+136) + 40) as bits.
type NumericRecord = (u32, i32, i32, Vec<i32>, Vec<i32>, Vec<bool>, u64);

/// A matrix row after `process_for_resolve`: the vtable offset and the row numbers (+56, with the count at +64).
type MatrixRow = (usize, Vec<i32>);

/// Read the g records, the fixed records, and the rows of the list at +304 of a subdiagram of the original. O(n).
///
/// # Safety
///
/// `s` must be a subdiagram of the original after `process_for_resolve`.
unsafe fn original_records(
    s: *const u8,
    ids: &HashMap<usize, u32>,
    base: usize,
) -> (Vec<NumericRecord>, Vec<NumericRecord>, Vec<MatrixRow>) {
    // SAFETY: the caller guarantees the subdiagram. Each count and array comes from it.
    unsafe {
        let ints = |a: *const u8, n: usize| (0..n).map(|i| read::<i32>(a, 4 * i)).collect::<Vec<i32>>();
        let records = |count: usize, array: usize| -> Vec<NumericRecord> {
            let n = usize::try_from(read::<i32>(s, count)).unwrap_or(0);
            let a: *const u8 = read(s, array);
            (0..n)
                .map(|i| {
                    let r = a.add(144 * i);
                    let k = usize::try_from(read::<i32>(r, 48)).unwrap_or(0);
                    let own: *const usize = read(r, 24);
                    let geometry: *const u8 = read(r, 136);
                    (
                        ids.get(&read::<usize>(r, 128)).copied().unwrap_or(0),
                        read(r, 60),
                        read(r, 64),
                        ints(read(r, 16), k),
                        ints(read(r, 40), k),
                        (0..k).map(|c| own.add(c).read_unaligned() == r.addr()).collect(),
                        if geometry.is_null() { 0 } else { read(geometry, 40) },
                    )
                })
                .collect()
        };
        let list: *const u8 = read(s, 304);
        let head: *const u8 = read(list, 8);
        let mut rows = Vec::new();
        let mut row = head;
        while !row.is_null() {
            let n = usize::try_from(read::<i32>(row, 64)).unwrap_or(0);
            rows.push((read::<usize>(row, 0) - base, ints(read(row, 56), n)));
            row = read(row, 16);
            if row == head {
                break;
            }
        }
        (records(48, 56), records(80, 88), rows)
    }
}

/// The records and the rows after `process_for_resolve`.
type Records = (Vec<NumericRecord>, Vec<NumericRecord>, Vec<MatrixRow>);

/// The vtable of `DCM2_dimension_row` in a row: the symbol 0xde8f80 and 16.
const DIMENSION_ROW_VTABLE: usize = 0xde8f90;

/// The angle scale S/(2π) of the two scenarios (S = 1) as bits: 0.15915494309189535.
const ANGLE_SCALE: u64 = 0x3fc4_5f30_6dc9_c883;

/// The records and the rows of the original after `process_for_resolve(false)` in the two scenarios (measured with
/// `PROBE=process`). The members are the point 3 and the line 2, and the fixed neighbours the point 4 and the line 1.
/// The four rows are in the order of the list (the last row first).
fn expected_records() -> Records {
    let one = 1.0_f64.to_bits();
    let record = |id, index, columns: [i32; 2], fixed, scale| {
        (id, 0, index, columns.to_vec(), vec![fixed; 2], vec![true; 2], scale)
    };
    (
        vec![record(3, 1, [0, 1], 0, one), record(2, 2, [2, 3], 0, ANGLE_SCALE)],
        vec![record(4, -1, [-1, -2], 1, one), record(1, -2, [-3, -4], 1, ANGLE_SCALE)],
        (0..4).rev().map(|n| (DIMENSION_ROW_VTABLE, vec![n])).collect(),
    )
}

/// Return the records and the rows of a subdiagram of the port in the form of [`original_records`]. O(n + m).
fn port_records(system: &System<PortApp>, s: &Subdiagram) -> Records {
    let g_id = |g| app_id(std::ptr::without_provenance(system.geometry(g).app.addr())).unwrap_or(0);
    let records = |records: &[dcm_core::numeric::subdiagram::NumericG]| -> Vec<NumericRecord> {
        records
            .iter()
            .map(|r| {
                (
                    g_id(r.node),
                    r.children,
                    r.index,
                    r.columns.clone(),
                    r.fixed.clone(),
                    r.owned.clone(),
                    r.angle_scale.to_bits(),
                )
            })
            .collect()
    };
    let rows = s
        .rows
        .iter()
        .rev()
        .map(|row| (DIMENSION_ROW_VTABLE, row.numbers.clone()))
        .collect();
    (records(&s.g), records(&s.fixed), rows)
}

/// `process_for_resolve(false)` (0xac7e40) of the port gives the result, the counts, the records, and the rows of the
/// original. The probe [`the_original_process_for_resolve`] measures the same facts on the original.
#[test]
fn process_for_resolve_agrees() {
    for file in SCENARIOS {
        let port = port_probe(file, |system, s| {
            let result = port_steps_to_process(system, s);
            let counts = [s.n, s.m, s.side, s.fixed_components, s.non_rigid];
            (result, counts, port_records(system, s))
        });
        eprintln!("{file}: port {port:?}");
        assert_eq!(port, (true, [4, 4, 4, 4, 0], expected_records()), "{file}");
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

/// Do the steps of `resolvable` (0xaca400) to `process_for_resolve(false)` on the subdiagram `s` of the original, and
/// return the result of `process_for_resolve`. The steps are those of [`original_first_steps`], `not_resolvable`,
/// `regenerate_required_parametrics`, `estimate_size`, `re_order_nodes`, `store_transform_substitutions`, and the
/// clear of the state (+196). The members of the two scenarios have no `numerically_singular` node, no help point, and
/// `always_solve` is false.
///
/// # Safety
///
/// `s` must be a constructed subdiagram of the original.
unsafe fn original_steps_to_process(locator: &Locator, s: *mut u8) -> u8 {
    // SAFETY: the subdiagram is constructed, and the signatures come from the decompiled text.
    unsafe {
        original_first_steps(locator, s);
        let not_resolvable: unsafe extern "C" fn(*mut u8) -> u8 =
            locator.function(NOT_RESOLVABLE).expect("not_resolvable");
        assert_eq!(not_resolvable(s), 0);
        for name in [
            REGENERATE_REQUIRED_PARAMETRICS,
            ESTIMATE_SIZE,
            RE_ORDER_NODES,
            STORE_TRANSFORM_SUBSTITUTIONS,
        ] {
            let f: unsafe extern "C" fn(*mut u8) = locator.function(name).expect(name);
            f(s);
        }
        s.add(196).cast::<i32>().write_unaligned(0);
        let process: unsafe extern "C" fn(*mut u8, bool) -> u8 =
            locator.function(PROCESS_FOR_RESOLVE).expect("process_for_resolve");
        process(s, PARAMETERS[6] != 0)
    }
}

/// Do the steps of [`original_steps_to_process`] on the port, and return the result of `process_for_resolve`.
fn port_steps_to_process(system: &mut System<PortApp>, s: &mut Subdiagram) -> bool {
    port_first_steps(system, s);
    assert!(!system.not_resolvable(s));
    system.regenerate_required_parametrics(s);
    system.estimate_size(s);
    system.re_order_nodes(s);
    system.store_transform_substitutions(s);
    s.state = 0;
    system.process_for_resolve(s, PARAMETERS[6] != 0)
}

/// `process_for_resolve(false)` (0xac7e40) of the original after the steps before it gives the result 1, n = m = s =
/// +168 = 4, +172 = 0, and the records and the rows of [`expected_records`]. The test [`process_for_resolve_agrees`]
/// compares the port with the same facts.
///
/// The probe also measures the bytes that the port takes as clear, +384 (−1 in `fix_scaling_freedom`), and the
/// duplicate byte +48 of each v record.
#[test]
fn the_original_process_for_resolve() {
    for file in SCENARIOS {
        original_probe(file, |locator, s, ids| {
            // SAFETY: the subdiagram is constructed. The record arrays and their counts come from it.
            unsafe {
                let result = original_steps_to_process(locator, s);
                let counts = COUNTS.map(|o| read::<i32>(s, o));
                eprintln!("{file}: process_for_resolve {result}, counts {counts:?}");
                let records = original_records(s, ids, locator.at(0));
                eprintln!("{file}: records {records:?}");
                assert_eq!((result, counts), (1, [4, 4, 4, 4, 0]), "{file}");
                assert_eq!(records, expected_records(), "{file}");
                let bytes = [358, 368, 376, 381, 382, 448].map(|o| read::<u8>(s, o));
                let dwords = [read::<i32>(s, 128), read::<i32>(s, 384)];
                let records: *const u8 = read(s, 72);
                let duplicates: Vec<u8> = (0..4).map(|i| read::<u8>(records, 88 * i + 48)).collect();
                eprintln!("{file}: bytes {bytes:?}, dwords {dwords:?}, duplicates {duplicates:?}");
                assert_eq!((bytes, dwords, duplicates), ([0; 6], [0, -1], vec![0; 4]), "{file}");
            }
        });
    }
}

/// The full `resolvable` (0xaca400) of the original gives the state 1, the estimate 4.943646008441448e-3, a_lin =
/// a_ang = 10ε·S_o, the counts of `process_for_resolve`, and no change of the parameters. The estimate comes from
/// `matrix_rank` (LABEL_147).
///
/// A run under `gdb` with breakpoints on `solve_constraints` (0x765850) and `initialise_accuracies` (0x75cae0) gives
/// one call of `solve_constraints`, from `full_pre_solve` in `DCM2_subdiagram_pre_solve::execute` (0x871360), and no
/// call of `initialise_accuracies`. The start of `solve_constraints` (0x76587b) is an inline copy of
/// `initialise_accuracies`. Thus the trial branch of `resolvable` does not call `solve_constraints`.
#[test]
fn the_original_resolvable() {
    for file in SCENARIOS {
        original_probe(file, |locator, s, _| {
            // SAFETY: the subdiagram is constructed, and the signature comes from the decompiled text. The estimate
            // and the parameters are local values that live during the call.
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
}

/// The facts of a full `resolvable`: the state, the estimate bits, the parameters, the counts, the bits of a_lin and
/// a_ang, the byte +361, the member states, and the dimension values.
type ResolvableFacts = (
    i32,
    u64,
    [u8; 7],
    [i32; 5],
    [u64; 2],
    bool,
    Vec<GeometryState>,
    Vec<Option<u64>>,
);

/// The full `resolvable` (0xaca400) of the port gives the facts of the original bit for bit: the state 1, the
/// estimate, the parameters, the counts, a_lin and a_ang, the byte +361, the member states after the end
/// (`reset_geometry_transform(false)` of each member), and the dimension values after the restore.
#[test]
fn resolvable_agrees() {
    for file in SCENARIOS {
        let Some(original) = original_probe(file, |locator, s, _| {
            // SAFETY: as in `the_original_resolvable`.
            unsafe {
                let resolvable: unsafe extern "C" fn(*mut u8, *mut f64, *mut u8, bool) -> i32 =
                    locator.function(RESOLVABLE).expect("resolvable");
                let mut estimate = f64::NAN;
                let mut params = PARAMETERS;
                let state = resolvable(s, &raw mut estimate, params.as_mut_ptr(), true);
                (
                    state,
                    estimate.to_bits(),
                    params,
                    COUNTS.map(|o| read::<i32>(s, o)),
                    [read::<u64>(s, 272), read::<u64>(s, 280)],
                    read::<u8>(s, 361) != 0,
                    original_member_states(s),
                    original_dimension_values(s),
                )
            }
        }) else {
            return;
        };
        let port: ResolvableFacts = port_probe(file, |system, s| {
            let mut params = dcm_core::numeric::params::SubResolvabilityParameters(PARAMETERS.map(|b| b != 0));
            let mut estimate = f64::NAN;
            let state = system.subdiagram_resolvable(s, &mut params, true, Some(&mut estimate));
            (
                state,
                estimate.to_bits(),
                params.0.map(u8::from),
                [s.n, s.m, s.side, s.fixed_components, s.non_rigid],
                [s.a_lin.to_bits(), s.a_ang.to_bits()],
                s.well_defined,
                s.g.iter().map(|r| port_geometry_state(system, r.node)).collect(),
                port_dimension_values(system, s),
            )
        });
        assert_eq!(port, original, "{file}: the full resolvable");
    }
}

/// `DCM2_subdiagram_state_cache::DCM2_subdiagram_state_cache(DCM2_subdiagram *, bool)`
const STATE_CACHE: &str = "_ZN27DCM2_subdiagram_state_cacheC1EP15DCM2_subdiagramb";

/// The size of a `DCM2_subdiagram_state_cache` (the `operator new(0x68)` of the pre-solve constructor).
const STATE_CACHE_SIZE: usize = 0x68;

/// `DCM2_subdiagram::jiggle_and_restart(double, bool)`
const JIGGLE_AND_RESTART: &str = "_ZN15DCM2_subdiagram18jiggle_and_restartEdb";

/// `DCM2_subdiagram_pre_solve::DCM2_subdiagram_pre_solve(DCM2_subdiagram *, DCM2_subdiagram_state_cache const &, bool)`
const PRE_SOLVE: &str = "_ZN25DCM2_subdiagram_pre_solveC1EP15DCM2_subdiagramRK27DCM2_subdiagram_state_cacheb";

/// `DCM2_subdiagram_pre_solve::execute()`
const PRE_SOLVE_EXECUTE: &str = "_ZN25DCM2_subdiagram_pre_solve7executeEv";

/// `DCM2_subdiagram_pre_solve::restore_from_cache()`
const PRE_SOLVE_RESTORE: &str = "_ZN25DCM2_subdiagram_pre_solve18restore_from_cacheEv";

/// `DCM2_subdiagram::relax_dimensions()`
const RELAX_DIMENSIONS: &str = "_ZN15DCM2_subdiagram16relax_dimensionsEv";

/// `DCM2_subdiagram::matrix_rank(DCM2_row_dependence *, double *, int *, bool, DCM2_matrix_rank_strategy)`
const MATRIX_RANK: &str = "_ZN15DCM2_subdiagram11matrix_rankEP19DCM2_row_dependencePdPib25DCM2_matrix_rank_strategy";

/// The facts of the trial path of the original. The geometry states are those of the members, in the member order.
#[derive(Debug)]
#[allow(dead_code, reason = "the probe prints the facts")]
struct TrialFacts {
    /// The counter +2368 of the object at +2696 of the system, before and after the add of m
    counter: [u64; 2],
    /// The byte 19 ("use best code") of the manager globals
    best_code: u8,
    /// For each member record: the byte +52 and the byte +120 of its numeric geometry (+136)
    record_bytes: Vec<(u8, u8)>,
    /// The member states after the state cache
    cached: Vec<GeometryState>,
    /// The result of `jiggle_and_restart(1.0, false)`
    jiggle: u8,
    /// The member states after the jiggle
    jiggled: Vec<GeometryState>,
    /// The mode (+40) and the cache pointer (+32, not null) of the pre-solve after its constructor
    pre_solve: (i32, bool),
    /// The result of `execute`
    execute: u8,
    /// The member states after `execute`
    solved: Vec<GeometryState>,
    /// The rank, the count, and the estimate bits of `matrix_rank`
    rank: (i32, i32, u64),
    /// The member states after `restore_from_cache`
    restored: Vec<GeometryState>,
    /// The dimension values of the v records after `restore_from_cache`, as bits
    values: Vec<Option<u64>>,
}

/// Return the geometry states of the members of a subdiagram of the original. O(n).
///
/// # Safety
///
/// `s` must be a subdiagram of the original after `collect_members`.
unsafe fn original_member_states(s: *const u8) -> Vec<GeometryState> {
    // SAFETY: the caller guarantees the subdiagram, thus each member record holds an active g node at +128.
    unsafe {
        let n = usize::try_from(read::<i32>(s, 48)).unwrap_or(0);
        let members: *const u8 = read(s, 56);
        (0..n)
            .map(|i| original_geometry_state(read::<*const c_void>(members, 144 * i + 128)).expect("a geometry state"))
            .collect()
    }
}

/// Replay the trial path of `resolvable` (0xaca400) on the original, one call at a time: the state cache, the add of m
/// to the counter, `jiggle_and_restart(1.0, false)`, the pre-solve with the parameter byte 4, `execute`,
/// `relax_dimensions`, `matrix_rank`, and `restore_from_cache` if `execute` gives a value that is not 0.
///
/// # Safety
///
/// `s` must be a subdiagram of the original after `process_for_resolve`.
unsafe fn original_trial_path(locator: &Locator, s: *mut u8) -> TrialFacts {
    // SAFETY: the subdiagram is constructed, and the signatures come from the decompiled text. The cache and the
    // pre-solve are zeroed buffers of their sizes. They stay allocated until the process stops.
    unsafe {
        let cache = alloc_zeroed(Layout::from_size_align(STATE_CACHE_SIZE, 16).expect("a layout"));
        let state_cache: unsafe extern "C" fn(*mut u8, *mut u8, bool) =
            locator.function(STATE_CACHE).expect("the state cache");
        state_cache(cache, s, false);
        let cached = original_member_states(s);
        let counter_object: *mut u8 = read(read::<*const u8>(s, 32), 2696);
        let before: u64 = read(counter_object, 2368);
        let m = u64::try_from(read::<i32>(s, 152)).expect("m is positive");
        counter_object.add(2368).cast::<u64>().write_unaligned(before + m);
        let best_code: u8 = read(read::<*const u8>(s, 8), 19);
        let members: *const u8 = read(s, 56);
        let record_bytes = (0..usize::try_from(read::<i32>(s, 48)).unwrap_or(0))
            .map(|i| {
                let r = members.add(144 * i);
                (read::<u8>(r, 52), read::<u8>(read::<*const u8>(r, 136), 120))
            })
            .collect();
        let jiggle_and_restart: unsafe extern "C" fn(*mut u8, f64, bool) -> u8 =
            locator.function(JIGGLE_AND_RESTART).expect("jiggle_and_restart");
        let jiggle = jiggle_and_restart(s, 1.0, false);
        let jiggled = original_member_states(s);
        let pre_solve = alloc_zeroed(Layout::from_size_align(64, 16).expect("a layout"));
        let constructor: unsafe extern "C" fn(*mut u8, *mut u8, *mut u8, bool) =
            locator.function(PRE_SOLVE).expect("the pre-solve");
        constructor(pre_solve, s, cache, PARAMETERS[4] != 0);
        let mode = (read::<i32>(pre_solve, 40), !read::<*const u8>(pre_solve, 32).is_null());
        let execute: unsafe extern "C" fn(*mut u8) -> u8 = locator.function(PRE_SOLVE_EXECUTE).expect("execute");
        let result = execute(pre_solve);
        let solved = original_member_states(s);
        let relax: unsafe extern "C" fn(*mut u8) = locator.function(RELAX_DIMENSIONS).expect("relax_dimensions");
        relax(s);
        let matrix_rank: unsafe extern "C" fn(*mut u8, *mut u8, *mut f64, *mut i32, bool, i32) -> i32 =
            locator.function(MATRIX_RANK).expect("matrix_rank");
        let mut estimate = f64::NAN;
        let mut count = -7;
        let rank = matrix_rank(
            s,
            std::ptr::null_mut(),
            &raw mut estimate,
            &raw mut count,
            read::<u8>(s, 144) != 0,
            i32::from(result),
        );
        if result != 0 {
            let restore: unsafe extern "C" fn(*mut u8) = locator.function(PRE_SOLVE_RESTORE).expect("restore");
            restore(pre_solve);
        }
        TrialFacts {
            counter: [before, read(counter_object, 2368)],
            best_code,
            record_bytes,
            cached,
            jiggle,
            jiggled,
            pre_solve: mode,
            execute: result,
            solved,
            rank: (rank, count, estimate.to_bits()),
            restored: original_member_states(s),
            values: original_dimension_values(s),
        }
    }
}

/// The facts of the trial path of the port, with the fields of [`TrialFacts`] that the port has.
struct PortTrialFacts {
    /// The counter before and after the add of m
    counter: [u64; 2],
    /// The member states after the state cache
    cached: Vec<GeometryState>,
    /// The result of `jiggle_and_restart(1.0, false)`
    jiggle: bool,
    /// The member states after the jiggle
    jiggled: Vec<GeometryState>,
    /// The mode and the cache of the pre-solve after its constructor
    pre_solve: (i32, bool),
    /// The result of `execute`
    execute: bool,
    /// The member states after `execute`
    solved: Vec<GeometryState>,
    /// The rank, the count, and the estimate bits of `matrix_rank`
    rank: (i32, i32, u64),
    /// The member states after `restore_from_cache`
    restored: Vec<GeometryState>,
    /// The dimension values of the v records after `restore_from_cache`, as bits
    values: Vec<Option<u64>>,
}

/// Do the trial path of `resolvable` on the port, as [`original_trial_path`] does on the original. O(n + m) and the
/// cost of the solve.
fn port_trial_path(system: &mut System<PortApp>, s: &mut Subdiagram) -> PortTrialFacts {
    let states = |system: &System<PortApp>, s: &Subdiagram| -> Vec<GeometryState> {
        s.g.iter().map(|r| port_geometry_state(system, r.node)).collect()
    };
    let main = system.state_cache(s, false);
    let cached = states(system, s);
    let before = system.trial_rows;
    system.trial_rows = before.wrapping_add_signed(i64::from(s.m));
    let jiggle = system.jiggle_and_restart(s, 1.0, false);
    let jiggled = states(system, s);
    let mut pre = system.pre_solve(s, PARAMETERS[4] != 0);
    let pre_solve = (pre.mode, pre.cache.is_some());
    let execute = system.execute_pre_solve(&mut pre, s, &main);
    let solved = states(system, s);
    system.relax_dimensions(s);
    let rank = system.subdiagram_matrix_rank(s, s.numerically_singular, i32::from(execute));
    if execute {
        system.restore_pre_solve(&mut pre, s);
    }
    PortTrialFacts {
        counter: [before, system.trial_rows],
        cached,
        jiggle,
        jiggled,
        pre_solve,
        execute,
        solved,
        rank: (rank.rank, rank.count, rank.estimate.to_bits()),
        restored: states(system, s),
        values: port_dimension_values(system, s),
    }
}

/// The replay of the trial path on the original gives the estimate of the full `resolvable`. Thus the replay has the
/// facts of each step of that path. The port agrees with the replay bit for bit: the counter, the member states after
/// the state cache, the jiggle, the member states after the jiggle, the mode and the cache of the pre-solve
/// constructor, the result of `execute` and the member states after it (the Newton loop of `solve_constraints`), the
/// rank, the count, and the estimate of `matrix_rank`, and the member states after the restore. The records of the
/// two scenarios have no byte +52 and no byte +120 of the numeric geometry.
#[test]
fn the_trial_path_agrees() {
    for file in SCENARIOS {
        let Some(facts) = original_probe(file, |locator, s, _| {
            // SAFETY: the subdiagram is constructed.
            unsafe {
                assert_eq!(original_steps_to_process(locator, s), 1);
                original_trial_path(locator, s)
            }
        }) else {
            return;
        };
        let port = port_probe(file, |system, s| {
            assert!(port_steps_to_process(system, s));
            port_trial_path(system, s)
        });
        assert_eq!(facts.record_bytes, vec![(0, 0); 2], "{file}: the record bytes");
        assert_eq!(port.counter, facts.counter, "{file}: the counter");
        assert_eq!(port.cached, facts.cached, "{file}: the states after the state cache");
        assert_eq!(port.jiggle, facts.jiggle != 0, "{file}: the result of the jiggle");
        assert_eq!(port.jiggled, facts.jiggled, "{file}: the states after the jiggle");
        assert_eq!(
            port.pre_solve, facts.pre_solve,
            "{file}: the mode and the cache of the pre-solve"
        );
        assert_eq!(port.execute, facts.execute != 0, "{file}: the result of execute");
        assert_eq!(port.solved, facts.solved, "{file}: the states after execute");
        assert_eq!(port.rank, facts.rank, "{file}: the rank, the count, and the estimate");
        assert_eq!(port.restored, facts.restored, "{file}: the states after the restore");
        assert_eq!(
            port.values, facts.values,
            "{file}: the dimension values after the restore"
        );
        let show = |name: &str, states: &[GeometryState]| {
            for (i, state) in states.iter().enumerate() {
                eprintln!("{file}: {name} member {i}\n{state}");
            }
        };
        eprintln!(
            "{file}: counter {:?}, best code {}, jiggle {}, pre-solve {:?}, execute {}, rank {:?}",
            facts.counter, facts.best_code, facts.jiggle, facts.pre_solve, facts.execute, facts.rank
        );
        show("cached", &facts.cached);
        show("jiggled", &facts.jiggled);
        show("solved", &facts.solved);
        show("restored", &facts.restored);
        assert_eq!(facts.rank.2, ESTIMATE, "{file}: the estimate is different");
    }
}

/// The rank, the count, and the estimate bits of the trial `matrix_rank` of the point 4 in `k2c_over_defined`, from the
/// calls 2 and 3 of `resolvable` (measured with `gdb`).
const OVER_DEFINED_RANK: (i32, i32, u64) = (2, 0, 0x3fe1_8eca_ee8c_49c4);

/// The trial path of the over-defined point 4 agrees with the original bit for bit in two scenarios.
///
/// - `k2c_over_defined`: the distances 12 and 13 and the coincident 14 to the fixed nodes 1, 2, and 5.
///   `solve_constraints(0, true)` of `full_pre_solve` fails, thus `presolve_without_dimensions` (0x870d70) removes
///   the rows of 12 and 13 and solves the coincident. Its result is 1, and the point moves onto the line 5.
/// - `k2_over_defined_point`: the three distances 10, 11, and 12 to the fixed points 1, 2, and 3. The pre-solve
///   without the dimensions removes the three rows.
///
/// Then the port does the outer solve (0x766e70) with the parameter byte 0, and the count of the independent rows
/// of the dependence +200. The outer solve gives 0 in the two scenarios (measured with `gdb`). In
/// `k2_over_defined_point`, `remove_dimensions` removes the three rows, thus the outer solve goes to LABEL_12 with
/// no solve.
#[test]
fn the_trial_path_of_the_over_defined_point_agrees() {
    const POINT: u32 = 4;
    for (file, rank) in [
        ("k2c_over_defined", Some(OVER_DEFINED_RANK)),
        ("k2_over_defined_point", None),
    ] {
        check_over_defined_point(file, POINT, rank);
    }
}

/// The steps of [`the_trial_path_of_the_over_defined_point_agrees`] for one scenario and its seed.
fn check_over_defined_point(file: &str, point: u32, measured: Option<(i32, i32, u64)>) {
    let Some(facts) = original_probe_of(file, point, |locator, s, _| {
        // SAFETY: the subdiagram is constructed.
        unsafe {
            assert_eq!(original_steps_to_process(locator, s), 1);
            original_trial_path(locator, s)
        }
    }) else {
        return;
    };
    let (port, outer, independent) = port_probe_of(file, point, |system, s| {
        assert!(port_steps_to_process(system, s));
        assert_eq!((s.n, s.m), (2, 3), "{file}");
        let port = port_trial_path(system, s);
        let (rank, count) = (port.rank.0, port.rank.1);
        let outer = system.solve_constraints_with_rank(s, PARAMETERS[0] != 0, rank, count);
        assert_eq!((s.m, s.side), (3, 3), "{file}: the rows after the outer solve");
        (port, outer, system.subdiagram_n_independent(s))
    });
    eprintln!(
        "{file}: execute {}, rank {:?}, outer solve {outer}, independent rows {independent}",
        facts.execute, facts.rank
    );
    assert_eq!(outer, 0, "{file}: the outer solve");
    assert_eq!(port.counter, facts.counter, "the counter");
    assert_eq!(port.counter, facts.counter, "the counter");
    assert_eq!(port.cached, facts.cached, "the states after the state cache");
    assert_eq!(port.jiggle, facts.jiggle != 0, "the result of the jiggle");
    assert_eq!(port.jiggled, facts.jiggled, "the states after the jiggle");
    assert_eq!(
        port.pre_solve, facts.pre_solve,
        "the mode and the cache of the pre-solve"
    );
    assert_eq!((port.execute, facts.execute), (true, 1), "the result of execute");
    assert_eq!(port.solved, facts.solved, "the states after execute");
    assert_eq!(port.rank, facts.rank, "the rank, the count, and the estimate");
    assert_eq!(port.restored, facts.restored, "the states after the restore");
    assert_eq!(port.values, facts.values, "the dimension values after the restore");
    if let Some(rank) = measured {
        assert_eq!(facts.rank, rank, "{file}: the facts of resolvable");
        assert_eq!(independent, 0, "{file}: the independent rows of n_independent");
    }
}

/// `DCM2_subdiagram::derivatives(matrix &, vector<double, 16> &)`
const DERIVATIVES: &str =
    "_ZN15DCM2_subdiagram11derivativesERN6DCubed4dcm26matrix2v16matrixERNS1_7utility2v16vectorIdLi16EEE";

/// `DCubed::dcm2::matrix::v1::matrix::matrix(int, int)`
const MATRIX: &str = "_ZN6DCubed4dcm26matrix2v16matrixC1Eii";

/// The size of a `DCubed::dcm2::matrix::v1::matrix` (the `operator new(0xE0)` of `DCM2_matrix_rank`).
const MATRIX_SIZE: usize = 0xE0;

/// The size of a `vector<double, 16>`: 16 values in place, the data pointer at +128, the count at +136, and the
/// capacity at +140.
const VECTOR_SIZE: usize = 144;

/// The Jacobian, the step limits, and the double +256 of a subdiagram, as bits. J is in column order.
type Jacobian = (Vec<u64>, Vec<u64>, u64);

/// Call `derivatives` (0xabd360) on the subdiagram `s` of the original with a zero matrix of s × s (+164) and a
/// vector of n (+148) zeros, and return the facts. O(s²).
///
/// # Safety
///
/// `s` must be a subdiagram of the original after `process_for_resolve`.
unsafe fn original_jacobian(locator: &Locator, s: *mut u8) -> Jacobian {
    // SAFETY: the subdiagram is constructed, and the signatures come from the decompiled text. The matrix and the
    // vector are zeroed buffers of their sizes. They stay allocated until the process stops.
    unsafe {
        let side = read::<i32>(s, 164);
        let n = read::<i32>(s, 148);
        let matrix = alloc_zeroed(Layout::from_size_align(MATRIX_SIZE, 16).expect("a layout"));
        let constructor: unsafe extern "C" fn(*mut u8, i32, i32) = locator.function(MATRIX).expect("the matrix");
        constructor(matrix, side, side);
        let vector = alloc_zeroed(Layout::from_size_align(VECTOR_SIZE, 16).expect("a layout"));
        vector.add(128).cast::<*mut u8>().write_unaligned(vector);
        vector.add(136).cast::<i32>().write_unaligned(n);
        vector.add(140).cast::<i32>().write_unaligned(16);
        let derivatives: unsafe extern "C" fn(*mut u8, *mut u8, *mut u8) =
            locator.function(DERIVATIVES).expect("derivatives");
        derivatives(s, matrix, vector);
        let values: *const u8 = read(matrix, 16);
        let cells = usize::try_from(read::<i32>(matrix, 8) * read::<i32>(matrix, 12)).unwrap_or(0);
        let j = (0..cells).map(|i| read::<u64>(values, 8 * i)).collect();
        let limits = (0..usize::try_from(n).unwrap_or(0))
            .map(|i| read::<u64>(vector, 8 * i))
            .collect();
        (j, limits, read(s, 256))
    }
}

/// Call [`System::subdiagram_derivatives`] on the port, as [`original_jacobian`] does on the original.
fn port_jacobian(system: &mut System<PortApp>, s: &Subdiagram) -> Jacobian {
    let side = usize::try_from(s.side).expect("the side");
    let mut j = dcm_matrix::Matrix::zeros(side, side);
    let mut limits = vec![0.0; usize::try_from(s.n).expect("n")];
    system.subdiagram_derivatives(s, &mut j, &mut limits);
    (
        j.as_column_major().iter().map(|v| v.to_bits()).collect(),
        limits.iter().map(|v| v.to_bits()).collect(),
        s.size_256.to_bits(),
    )
}

/// At the state after the jiggle of the trial path, the port gives the Jacobian and the step limits of the original
/// bit for bit, and `relax_dimensions` and `matrix_rank(null, &e, &c, +144, 1)` give the second target
/// ([`JIGGLED_RANK`]).
#[test]
fn the_jacobian_and_the_rank_after_the_jiggle_agree() {
    for file in SCENARIOS {
        let Some(original) = original_probe(file, |locator, s, _| {
            // SAFETY: the subdiagram is constructed.
            unsafe {
                assert_eq!(original_steps_to_process(locator, s), 1);
                let jiggle_and_restart: unsafe extern "C" fn(*mut u8, f64, bool) -> u8 =
                    locator.function(JIGGLE_AND_RESTART).expect("jiggle_and_restart");
                assert_eq!(jiggle_and_restart(s, 1.0, false), 1);
                original_jacobian(locator, s)
            }
        }) else {
            return;
        };
        let (port, rank) = port_probe(file, |system, s| {
            assert!(port_steps_to_process(system, s));
            assert!(system.jiggle_and_restart(s, 1.0, false));
            let jacobian = port_jacobian(system, s);
            system.relax_dimensions(s);
            let rank = system.subdiagram_matrix_rank(s, s.numerically_singular, 1);
            (jacobian, rank)
        });
        let show = |bits: &[u64]| -> Vec<f64> { bits.iter().map(|&b| f64::from_bits(b)).collect() };
        eprintln!(
            "{file}: original J {:?}, limits {:?}, +256 {}",
            show(&original.0),
            show(&original.1),
            f64::from_bits(original.2)
        );
        assert_eq!(port.0, original.0, "{file}: the Jacobian, port {:?}", show(&port.0));
        assert_eq!(port.1, original.1, "{file}: the step limits, port {:?}", show(&port.1));
        assert_eq!(
            (rank.rank, rank.count, rank.estimate.to_bits()),
            JIGGLED_RANK,
            "{file}: the second target, port {rank:?}"
        );
    }
}

/// The steps of `full_pre_solve` (0x871240) as mangled names, in their order.
const PRE_SOLVE_STEPS: [&str; 7] = [
    "_ZN25DCM2_subdiagram_pre_solve26solve_external_equal_distsEv",
    "_ZN25DCM2_subdiagram_pre_solve23jiggle_dimension_valuesEv",
    "_ZN25DCM2_subdiagram_pre_solve16pre_solve_case_1Ev",
    "_ZN25DCM2_subdiagram_pre_solve16pre_solve_case_2Ev",
    "_ZN25DCM2_subdiagram_pre_solve16pre_solve_case_3Ev",
    "_ZN25DCM2_subdiagram_pre_solve16pre_solve_case_4Ev",
    "_ZN25DCM2_subdiagram_pre_solve16pre_solve_case_5Ev",
];

/// `DCM2_subdiagram::solve_constraints(int, bool)`
const SOLVE_CONSTRAINTS: &str = "_ZN15DCM2_subdiagram17solve_constraintsEib";

/// The values (+48 of the dimension data) of the four v records after `jiggle_dimension_values`, as bits: 0, 3.0,
/// 2.0, and 0.5 before it.
const JIGGLED_DIMENSION_VALUES: [u64; 4] = [0, 0x4008_020e_64c1_48ff, 0x4000_0210_7fc8_33c9, 0x3fe0_0002_1f56_d830];

/// The second target: the rank, the count, and the estimate bits of `matrix_rank(null, &e, &c, +144, 1)` after
/// `relax_dimensions` at the state after the jiggle, with no dimension jiggle and no solve (4.281840461333076e-2).
const JIGGLED_RANK: (i32, i32, u64) = (4, 0, 0x3fa5_ec4b_3ef6_5971);

/// Return the value (+48 of the dimension data at +112) of each v record of a subdiagram of the original, or `None`
/// for a d node with no dimension data. O(m).
///
/// # Safety
///
/// `s` must be a subdiagram of the original after `collect_members`.
unsafe fn original_dimension_values(s: *const u8) -> Vec<Option<u64>> {
    // SAFETY: the caller guarantees the subdiagram. Each v record holds an active d node at +0.
    unsafe {
        let records: *const u8 = read(s, 72);
        (0..usize::try_from(read::<i32>(s, 64)).unwrap_or(0))
            .map(|i| {
                let data: *const u8 = read(read::<*const u8>(records, 88 * i), 112);
                (!data.is_null()).then(|| read::<u64>(data, 48))
            })
            .collect()
    }
}

/// Measure the steps of the pre-solve of the original one at a time, after the state cache and the jiggle: the
/// constructor, `solve_external_equal_dists`, `jiggle_dimension_values`, the pre-solve cases 1 to 5 until one gives
/// a value that is not 0, and `solve_constraints(0, true)` with +373 set, as `full_pre_solve` (0x871240) does.
/// The test prints the dimension values and the member states after each step, and asserts the facts that the port
/// uses: the mode 0 and a cache in the constructor, a result that is not 0 from `solve_constraints`, and the estimate
/// of `matrix_rank` after it.
///
/// A second target for the port of `matrix_rank` without the Newton loop: `matrix_rank(null, &e, &c, +144, 1)` after
/// `relax_dimensions` at the state after the jiggle.
#[test]
fn the_original_pre_solve_steps() {
    for file in SCENARIOS {
        original_probe(file, |locator, s, _| {
            // SAFETY: the subdiagram is constructed, and the signatures come from the decompiled text. The cache and
            // the pre-solve are zeroed buffers of their sizes, which stay allocated until the process stops.
            unsafe {
                assert_eq!(original_steps_to_process(locator, s), 1);
                let cache = alloc_zeroed(Layout::from_size_align(STATE_CACHE_SIZE, 16).expect("a layout"));
                let state_cache: unsafe extern "C" fn(*mut u8, *mut u8, bool) =
                    locator.function(STATE_CACHE).expect("the state cache");
                state_cache(cache, s, false);
                let jiggle_and_restart: unsafe extern "C" fn(*mut u8, f64, bool) -> u8 =
                    locator.function(JIGGLE_AND_RESTART).expect("jiggle_and_restart");
                assert_eq!(jiggle_and_restart(s, 1.0, false), 1);
                let show = |name: &str| {
                    eprintln!("{file}: {name}: dimension values {:x?}", original_dimension_values(s));
                    for (i, state) in original_member_states(s).iter().enumerate() {
                        eprintln!("{file}: {name} member {i}\n{state}");
                    }
                };
                show("jiggled");
                let pre_solve = alloc_zeroed(Layout::from_size_align(64, 16).expect("a layout"));
                let constructor: unsafe extern "C" fn(*mut u8, *mut u8, *mut u8, bool) =
                    locator.function(PRE_SOLVE).expect("the pre-solve");
                constructor(pre_solve, s, cache, PARAMETERS[4] != 0);
                assert_eq!(read::<i32>(pre_solve, 40), 0, "{file}: the mode of the pre-solve");
                assert!(
                    !read::<*const u8>(pre_solve, 32).is_null(),
                    "{file}: the cache of the pre-solve"
                );
                // `solve_external_equal_dists` and `jiggle_dimension_values` return no value.
                for name in &PRE_SOLVE_STEPS[..2] {
                    let step: unsafe extern "C" fn(*mut u8) = locator.function(name).expect(name);
                    step(pre_solve);
                    show(name);
                }
                let jiggled = (original_dimension_values(s), original_member_states(s));
                assert_eq!(
                    jiggled.0,
                    JIGGLED_DIMENSION_VALUES.map(Some),
                    "{file}: jiggle_dimension_values"
                );
                for name in &PRE_SOLVE_STEPS[2..] {
                    let case: unsafe extern "C" fn(*mut u8) -> u8 = locator.function(name).expect(name);
                    assert_eq!(case(pre_solve), 0, "{file}: {name}");
                }
                let after_cases = (original_dimension_values(s), original_member_states(s));
                assert_eq!(after_cases, jiggled, "{file}: the pre-solve cases change the state");
                s.add(373).write(1);
                let solve: unsafe extern "C" fn(*mut u8, i32, bool) -> u8 =
                    locator.function(SOLVE_CONSTRAINTS).expect("solve_constraints");
                let solved = solve(s, 0, true);
                s.add(373).write(0);
                show(&format!("solve_constraints gives {solved}"));
                assert_ne!(solved, 0, "{file}: solve_constraints");
                let relax: unsafe extern "C" fn(*mut u8) = locator.function(RELAX_DIMENSIONS).expect("relax");
                relax(s);
                let matrix_rank: unsafe extern "C" fn(*mut u8, *mut u8, *mut f64, *mut i32, bool, i32) -> i32 =
                    locator.function(MATRIX_RANK).expect("matrix_rank");
                let (mut estimate, mut count) = (f64::NAN, -7);
                let rank = matrix_rank(
                    s,
                    std::ptr::null_mut(),
                    &raw mut estimate,
                    &raw mut count,
                    read::<u8>(s, 144) != 0,
                    1,
                );
                eprintln!(
                    "{file}: matrix_rank after the solve: {rank}, {count}, {:#x}",
                    estimate.to_bits()
                );
                assert_eq!(estimate.to_bits(), ESTIMATE, "{file}: the estimate after the solve");
            }
        });
        original_probe(file, |locator, s, _| {
            // SAFETY: as above.
            unsafe {
                assert_eq!(original_steps_to_process(locator, s), 1);
                let jiggle_and_restart: unsafe extern "C" fn(*mut u8, f64, bool) -> u8 =
                    locator.function(JIGGLE_AND_RESTART).expect("jiggle_and_restart");
                assert_eq!(jiggle_and_restart(s, 1.0, false), 1);
                let relax: unsafe extern "C" fn(*mut u8) = locator.function(RELAX_DIMENSIONS).expect("relax");
                relax(s);
                let matrix_rank: unsafe extern "C" fn(*mut u8, *mut u8, *mut f64, *mut i32, bool, i32) -> i32 =
                    locator.function(MATRIX_RANK).expect("matrix_rank");
                let (mut estimate, mut count) = (f64::NAN, -7);
                let rank = matrix_rank(
                    s,
                    std::ptr::null_mut(),
                    &raw mut estimate,
                    &raw mut count,
                    read::<u8>(s, 144) != 0,
                    1,
                );
                eprintln!(
                    "{file}: matrix_rank after the jiggle: {rank}, {count}, {:e} [{:#x}]",
                    estimate,
                    estimate.to_bits()
                );
                assert_eq!(
                    (rank, count, estimate.to_bits()),
                    JIGGLED_RANK,
                    "{file}: the second target"
                );
            }
        });
    }
}

/// Return the value (+48 of the dimension data) of each v record of a subdiagram of the port, as bits. O(m).
fn port_dimension_values(system: &System<PortApp>, s: &Subdiagram) -> Vec<Option<u64>> {
    s.v.iter()
        .map(|r| {
            let data = match r.node {
                VNode::D(d) => &system.d_nodes[d].data,
                VNode::R(n) => &system.r_nodes[n].data,
            };
            Some(data.value.to_bits())
        })
        .collect()
}

/// After the jiggle of the trial path and the pre-solve constructor, `jiggle_dimension_values` of the port gives the
/// values of the original ([`JIGGLED_DIMENSION_VALUES`]) bit for bit. The pre-solve cases 1 to 5 give 0, as on the
/// original, and change nothing.
#[test]
fn jiggle_dimension_values_agrees() {
    for file in SCENARIOS {
        let (values, cases) = port_probe(file, |system, s| {
            assert!(port_steps_to_process(system, s));
            assert!(system.jiggle_and_restart(s, 1.0, false));
            let pre = system.pre_solve(s, PARAMETERS[4] != 0);
            assert_eq!(pre.mode, 0, "{file}: the mode of the pre-solve");
            system.jiggle_dimension_values(s);
            let values = port_dimension_values(system, s);
            let cases = [
                system.pre_solve_case_1(s),
                system.pre_solve_case_2(s),
                system.pre_solve_case_3(s),
                system.pre_solve_case_4(s),
                system.pre_solve_case_5(s),
            ];
            assert_eq!(
                port_dimension_values(system, s),
                values,
                "{file}: the cases change the values"
            );
            (values, cases)
        });
        assert_eq!(
            values,
            JIGGLED_DIMENSION_VALUES.map(Some),
            "{file}: jiggle_dimension_values"
        );
        assert_eq!(cases, [false; 5], "{file}: the pre-solve cases");
    }
}

/// `DCM2_subdiagram::initialise_accuracies()`
const INITIALISE_ACCURACIES: &str = "_ZN15DCM2_subdiagram21initialise_accuraciesEv";

/// The three cases of the accuracy test: the size S_o (+248) and the angle scale (+400) after `resolvable`, or a
/// replacement value for each. `None` keeps the value of `resolvable`.
const ACCURACY_CASES: [(Option<f64>, Option<f64>); 3] =
    [(None, None), (Some(1.0e20), None), (Some(1.0e20), Some(1.0e-30))];

/// `initialise_accuracies` (0x75cae0) of the port gives the bits of a_lin (+272), a_ang (+280), and the angle scale
/// (+400) of the original after `resolvable`: with the size of `resolvable`, with a size that is more than the linear
/// resolution, and with an angle scale that is less than 10ε over the angular resolution.
#[test]
fn initialise_accuracies_agrees() {
    for file in SCENARIOS {
        for (size, scale) in ACCURACY_CASES {
            let Some(original) = original_probe(file, |locator, s, _| {
                // SAFETY: as in `the_original_resolvable`. The two writes go to doubles of the subdiagram.
                unsafe {
                    let resolvable: unsafe extern "C" fn(*mut u8, *mut f64, *mut u8, bool) -> i32 =
                        locator.function(RESOLVABLE).expect("resolvable");
                    let mut estimate = f64::NAN;
                    let mut params = PARAMETERS;
                    assert_eq!(resolvable(s, &raw mut estimate, params.as_mut_ptr(), true), 1);
                    if let Some(size) = size {
                        s.add(248).cast::<f64>().write_unaligned(size);
                    }
                    if let Some(scale) = scale {
                        s.add(400).cast::<f64>().write_unaligned(scale);
                    }
                    let f: unsafe extern "C" fn(*mut u8) =
                        locator.function(INITIALISE_ACCURACIES).expect("initialise_accuracies");
                    f(s);
                    [272, 280, 400].map(|o| read::<u64>(s, o))
                }
            }) else {
                return;
            };
            let port = port_probe(file, |system, s| {
                let mut params = dcm_core::numeric::params::SubResolvabilityParameters(PARAMETERS.map(|b| b != 0));
                assert_eq!(system.subdiagram_resolvable(s, &mut params, true, None), 1);
                if let Some(size) = size {
                    let mut sizes = s.size.expect("a size");
                    sizes.size_origin = size;
                    s.size = Some(sizes);
                }
                if let Some(scale) = scale {
                    s.scales.scales[0] = scale;
                }
                system.subdiagram_initialise_accuracies(s);
                [s.a_lin, s.a_ang, s.scales.scales[0]].map(f64::to_bits)
            });
            eprintln!("{file} {size:?} {scale:?}: {:?}", original.map(f64::from_bits));
            assert_eq!(port, original, "{file} {size:?} {scale:?}: initialise_accuracies");
        }
    }
}

/// `DCM2_idimension_system::resolve_more(bool)`
const RESOLVE_MORE: &str = "_ZN22DCM2_idimension_system12resolve_moreEb";

/// The vtable of `DCM2_numerical_g_node` (the constructor 0x360200 writes `off_DB3F90`).
const NUMERICAL_G_NODE_VTABLE: usize = 0xdb3f90;

/// The facts of a partition after `resolve_more(true)` with the backdoor: the lists, the internal status (+72) of
/// each g node and d node by scenario id, the bit 0x8000 of +296 of each d node, the sequence number (+320) of the
/// numeric node, the ids of the nodes with the numeric node as computing object (+304), and the constraint correction
/// (+56) of each v record.
#[derive(PartialEq, Debug)]
struct PlanFacts {
    /// The lists of the partition
    lists: dcm_oracle::lists::PartitionLists,
    /// The status of each g node, by id
    g_statuses: Vec<(u32, i32)>,
    /// The status and the bit 0x8000 of each d node, by id
    d_statuses: Vec<(u32, i32, bool)>,
    /// The sequence number of the numeric node
    sequence: i32,
    /// The ids of the members, in increasing order
    computing: Vec<u32>,
    /// The constraint correction of each v record
    corrections: Vec<i32>,
    /// The degree of singularity of the subdiagram (dword 652, +2608). The port keeps no such field: the state 1
    /// gives 0.
    degree: i32,
}

/// `resolve_more(true)` (0x64a0a0) of the port with the backdoor gives the plan of the original: one numeric node in
/// `resolved_list` after its two members, the statuses 11, the bit 0x8000 of the d nodes, the passive bonds of the
/// fixed neighbours, the sequence number, the computing objects, and the constraint corrections 0.
#[test]
fn resolve_more_with_the_numeric_node_agrees() {
    for file in SCENARIOS {
        let scenario = scenario(file);
        let g_ids: Vec<u32> = scenario.geometry.iter().map(|g| g.id).collect();
        let d_ids: Vec<u32> = scenario.dimensions.iter().map(|d| d.id).collect();
        let Some(original) = original_probe(file, |locator, s, ids| {
            // SAFETY: the subdiagram holds the partition at +32. The signature comes from the decompiled text. After
            // the call, each list of the partition is active, and the numeric node holds its subdiagram at +528.
            unsafe {
                let p: *mut c_void = read(s, 32);
                let resolve_more: unsafe extern "C" fn(*mut c_void, bool) -> bool =
                    locator.function(RESOLVE_MORE).expect("resolve_more");
                assert!(resolve_more(p, true), "{file}: resolve_more");
                let id_of = |node: *const c_void| ids.get(&node.addr()).copied();
                let lists = original_lists(p, id_of);
                let by_id: HashMap<u32, usize> = ids.iter().map(|(&a, &i)| (i, a)).collect();
                let node_of = |id: u32| std::ptr::with_exposed_provenance::<u8>(by_id[&id]);
                let g_statuses = g_ids.iter().map(|&i| (i, read::<i32>(node_of(i), 72))).collect();
                let d_statuses = d_ids
                    .iter()
                    .map(|&i| {
                        (
                            i,
                            read::<i32>(node_of(i), 72),
                            read::<u32>(node_of(i), 296) & 0x8000 != 0,
                        )
                    })
                    .collect();
                let list: *const u8 = read(p.cast(), 72);
                let head: *const u8 = read(list, 8);
                let mut numeric = std::ptr::null::<u8>();
                let mut g = head;
                while !g.is_null() {
                    if read::<usize>(g, 0) == locator.at(NUMERICAL_G_NODE_VTABLE) {
                        numeric = g;
                    }
                    g = read(g, 16);
                    if g == head {
                        break;
                    }
                }
                assert!(!numeric.is_null(), "{file}: no numeric node in resolved_list");
                let computing = g_ids
                    .iter()
                    .copied()
                    .filter(|&i| read::<*const u8>(node_of(i), 304) == numeric)
                    .collect();
                let sub: *const u8 = read(numeric, 528);
                let records: *const u8 = read(sub, 72);
                let corrections = (0..usize::try_from(read::<i32>(sub, 64)).unwrap_or(0))
                    .map(|k| read::<i32>(records, 88 * k + 56))
                    .collect();
                PlanFacts {
                    lists,
                    g_statuses,
                    d_statuses,
                    sequence: read(numeric, 320),
                    computing,
                    corrections,
                    degree: read(sub, 2608),
                }
            }
        }) else {
            return;
        };
        eprintln!("{file}: {original:?}");
        let port = port_probe(file, |system, s| {
            let list = system.g_nodes[s.seed].links.list();
            let p = system
                .partition_list
                .iter()
                .copied()
                .find(|&p| Some(system.partitions[p].unknown) == list)
                .expect("a partition holds the seed");
            assert!(system.resolve_more(p, true), "{file}: resolve_more of the port");
            let id_of = |g: u32| {
                system
                    .g_nodes
                    .iter()
                    .find(|(_, n)| {
                        n.original.is_none()
                            && app_id(std::ptr::without_provenance(system.geometries[n.geometry].app.addr())) == Some(g)
                    })
                    .map(|(id, _)| id)
                    .expect("a g node of the scenario")
            };
            let d_of = |d: u32| {
                system
                    .d_nodes
                    .iter()
                    .find(|(_, n)| app_id(std::ptr::without_provenance(n.app.addr())) == Some(d))
                    .map(|(id, _)| id)
                    .expect("a d node of the scenario")
            };
            let resolved = system.partitions[p].resolved;
            let numeric = dcm_core::model::list::nodes_of(&system.g_nodes, &system.g_lists, resolved)
                .into_iter()
                .find(|&g| system.g_nodes[g].subdiagram.is_some())
                .expect("a numeric node in resolved_list");
            let sub = system.g_nodes[numeric].subdiagram.as_ref().expect("the subdiagram");
            PlanFacts {
                lists: port_lists(system, p),
                g_statuses: g_ids
                    .iter()
                    .map(|&i| (i, system.g_nodes[id_of(i)].s_status[0]))
                    .collect(),
                d_statuses: d_ids
                    .iter()
                    .map(|&i| {
                        let d = &system.d_nodes[d_of(i)];
                        (i, d.s_status[0], d.flags & 0x8000 != 0)
                    })
                    .collect(),
                sequence: system.g_nodes[numeric].sequence,
                computing: g_ids
                    .iter()
                    .copied()
                    .filter(|&i| system.g_nodes[id_of(i)].computing_object == Some(numeric))
                    .collect(),
                corrections: sub.v.iter().map(|v| v.constraint_correction).collect(),
                degree: 0,
            }
        });
        assert_eq!(port, original, "{file}: the plan after resolve_more");
    }
}

/// `DCM2_subdiagram::process_for_compute(bool, bool *, DCM2_pruned_bonds *, bool)`
const PROCESS_FOR_COMPUTE: &str = "_ZN15DCM2_subdiagram19process_for_computeEbPbP17DCM2_pruned_bondsb";

/// `DCM2_subdiagram::solve_numerically(bool, bool, bool, double *, bool *, bool, int *, int *)`
const SOLVE_NUMERICALLY: &str = "_ZN15DCM2_subdiagram17solve_numericallyEbbbPdPbbPiS2_";

/// Run `resolve_more(true)` (0x64a0a0) on the partition of the subdiagram `s` of the original, and return the numeric
/// node of `resolved_list` and its subdiagram (+528). O(n) in the nodes of the list.
///
/// # Safety
///
/// `s` must be a constructed subdiagram of the original. The partition is at its +32.
unsafe fn original_numeric_node(locator: &Locator, s: *mut u8) -> (*mut u8, *mut u8) {
    // SAFETY: as in `resolve_more_with_the_numeric_node_agrees`.
    unsafe {
        let p: *mut c_void = read(s, 32);
        let resolve_more: unsafe extern "C" fn(*mut c_void, bool) -> bool =
            locator.function(RESOLVE_MORE).expect("resolve_more");
        assert!(resolve_more(p, true), "resolve_more");
        let list: *const u8 = read(p.cast(), 72);
        let head: *mut u8 = read(list, 8);
        let mut g = head;
        while !g.is_null() {
            if read::<usize>(g, 0) == locator.at(NUMERICAL_G_NODE_VTABLE) {
                return (g, read(g, 528));
            }
            g = read(g, 16);
            if g == head {
                break;
            }
        }
        panic!("no numeric node in resolved_list")
    }
}

/// The bytes of a subdiagram that `DCM2_subdiagram::compute` (0x762f50) and `process_for_compute` (0xac8e20) read.
const COMPUTE_BYTES: [usize; 19] = [
    178, 356, 358, 360, 363, 364, 366, 367, 369, 370, 371, 372, 373, 376, 377, 378, 381, 383, 448,
];

/// The facts of the numeric node compute of the original (measured with `the_original_numeric_compute`).
#[derive(PartialEq, Debug)]
struct ComputeFacts {
    /// The bytes [`COMPUTE_BYTES`] after `resolve_more`
    bytes: Vec<u8>,
    /// The dword +384 and the pointer +184 (null or not) after `resolve_more`
    pair_and_centre: (i32, bool),
    /// The result and the out flag of `process_for_compute(false, &flag, null, false)`
    processed: (u8, u8),
    /// The dwords n (+148), m (+152), +156, +160, s (+164), +168, and +172 after `process_for_compute`
    counts: [i32; 7],
    /// The bits of S_o (+248), +256, and the angle scale (+400) after `process_for_compute`
    sizes: [u64; 3],
    /// The records and the rows after `process_for_compute`
    records: Records,
    /// The result, the residual bits, the done flag, the iteration count, and the limit of `solve_numerically`
    solved: (i32, u64, u8, i32, i32),
    /// The bits of a_lin (+272) and a_ang (+280) after `solve_numerically`
    accuracies: [u64; 2],
    /// The geometry states of the members after `solve_numerically`
    members: Vec<GeometryState>,
}

/// Do `process_for_compute` (0xac8e20) and `solve_numerically` (0x75fe60) of the pass 4 on the subdiagram of the numeric
/// node of the original after `resolve_more(true)`, and return the facts. Before `process_for_compute`, the probe
/// writes the bytes of the pass setup of `compute`: +178 = 0, +369 = 1 (f7 = 0), +377 = 0, and the word +448 = 0.
///
/// # Safety
///
/// `s` must be a constructed subdiagram of the original after the pre-resolve stage.
unsafe fn original_compute_facts(locator: &Locator, s: *mut u8, ids: &HashMap<usize, u32>) -> ComputeFacts {
    // SAFETY: the signatures come from the decompiled text and the disassembly (0x75fe60: the bools a1, a2, and a3 in
    // esi, edx, and ecx, then r8, r9, a6 on the stack, a7, and a8).
    unsafe {
        let (_, sub) = original_numeric_node(locator, s);
        let bytes = COMPUTE_BYTES.iter().map(|&o| read::<u8>(sub, o)).collect();
        let pair_and_centre = (read::<i32>(sub, 384), !read::<*const u8>(sub, 184).is_null());
        sub.add(178).write(0);
        sub.add(369).write(1);
        sub.add(377).write(0);
        sub.add(448).cast::<u16>().write_unaligned(0);
        let process: unsafe extern "C" fn(*mut u8, bool, *mut u8, *mut c_void, bool) -> u8 =
            locator.function(PROCESS_FOR_COMPUTE).expect("process_for_compute");
        let mut flag = 0_u8;
        let result = process(sub, false, &raw mut flag, std::ptr::null_mut(), false);
        let counts = [148, 152, 156, 160, 164, 168, 172].map(|o| read::<i32>(sub, o));
        let sizes = [248, 256, 400].map(|o| read::<u64>(sub, o));
        let records = original_records(sub, ids, locator.at(0));
        let solve: unsafe extern "C" fn(*mut u8, bool, bool, bool, *mut f64, *mut u8, bool, *mut i32, *mut i32) -> i32 =
            locator.function(SOLVE_NUMERICALLY).expect("solve_numerically");
        let (mut residual, mut done, mut iterations, mut limit) = (f64::NAN, 0_u8, -1_i32, -1_i32);
        let status = solve(
            sub,
            true,
            true,
            flag != 0,
            &raw mut residual,
            &raw mut done,
            false,
            &raw mut iterations,
            &raw mut limit,
        );
        let n = usize::try_from(read::<i32>(sub, 48)).unwrap_or(0);
        let array: *const u8 = read(sub, 56);
        let members = (0..n)
            .map(|i| original_geometry_state(read::<*const c_void>(array, 144 * i + 128)).expect("a geometry state"))
            .collect();
        ComputeFacts {
            bytes,
            pair_and_centre,
            processed: (result, flag),
            counts,
            sizes,
            records,
            solved: (status, residual.to_bits(), done, iterations, limit),
            accuracies: [272, 280].map(|o| read::<u64>(sub, o)),
            members,
        }
    }
}

/// Do the steps of [`original_compute_facts`] on the port, and return the same facts. The port keeps no copy of the
/// bytes of [`COMPUTE_BYTES`], thus the bytes are those of the original. O(n + m) and the cost of the solve.
fn port_compute_facts(system: &mut System<PortApp>, s: &Subdiagram, bytes: Vec<u8>) -> ComputeFacts {
    let list = system.g_nodes[s.seed].links.list();
    let p = system
        .partition_list
        .iter()
        .copied()
        .find(|&p| Some(system.partitions[p].unknown) == list)
        .expect("a partition holds the seed");
    assert!(system.resolve_more(p, true), "resolve_more of the port");
    let resolved = system.partitions[p].resolved;
    let numeric = dcm_core::model::list::nodes_of(&system.g_nodes, &system.g_lists, resolved)
        .into_iter()
        .find(|&g| system.g_nodes[g].subdiagram.is_some())
        .expect("a numeric node in resolved_list");
    let mut sub = *system.g_nodes[numeric].subdiagram.take().expect("the subdiagram");
    sub.modified = false;
    sub.flag_369 = true;
    let processed = system.process_for_compute(p, &mut sub, false, false, false);
    let counts = [
        sub.n,
        sub.m,
        sub.m_156,
        sub.m_160,
        sub.side,
        sub.fixed_components,
        sub.non_rigid,
    ];
    let size = sub.size.expect("the sizes");
    let sizes = [size.size_origin, sub.size_256, sub.scales.scales[0]].map(f64::to_bits);
    let records = port_records(system, &sub);
    let params = dcm_core::numeric::newton::NewtonParameters {
        process_flag: processed.1,
        translations: false,
        normal: true,
        degenerate_attempts: 7,
        degenerate: true,
    };
    let result = system.solve_numerically(&mut sub, &params);
    let members = sub.g.iter().map(|r| port_geometry_state(system, r.node)).collect();
    let facts = ComputeFacts {
        bytes,
        pair_and_centre: (-1, false),
        processed: (u8::from(processed.0), u8::from(processed.1)),
        counts,
        sizes,
        records,
        solved: (
            result.status,
            result.residual.to_bits(),
            1,
            result.iterations,
            result.limit,
        ),
        accuracies: [sub.a_lin, sub.a_ang].map(f64::to_bits),
        members,
    };
    system.g_nodes[numeric].subdiagram = Some(Box::new(sub));
    facts
}

/// `process_for_compute` (0xac8e20) and `solve_numerically` (0x75fe60) of the port, with the parameters of the pass
/// 4, give the facts of the original after `resolve_more(true)`: the counts, the sizes, the records, the status 3,
/// the residual, the 4 iterations, the accuracies, the bits of the transforms of the members, and their flag word
/// +372.
#[test]
fn the_numeric_compute_steps_agree() {
    for file in SCENARIOS {
        let Some(original) = original_probe(file, |locator, s, ids| {
            // SAFETY: the subdiagram is constructed after the pre-resolve stage.
            unsafe { original_compute_facts(locator, s, ids) }
        }) else {
            return;
        };
        eprintln!("{file}: original {:?} {:?}", original.solved, original.pair_and_centre);
        let bytes = original.bytes.clone();
        let port = port_probe(file, |system, s| port_compute_facts(system, s, bytes));
        for (o, p) in original.members.iter().zip(&port.members) {
            eprintln!("original\n{o}\nport\n{p}");
        }
        assert_eq!(port, original, "{file}: the numeric compute steps");
    }
}

/// The scenario with a subdiagram that has no fixed neighbour, and the scenario id of its seed. `seek_numerical` gives
/// the point 5 to the constructor (0xabd7d0) with the flag 0 (measured with `gdb`).
const NO_FIXED_NEIGHBOUR: (&str, u32) = ("k2_over_defined_point", 5);

/// The facts of a subdiagram after `re_order_nodes` and `process_for_resolve`: the members, the bits of the centre
/// (+288, +296), the result of `process_for_resolve`, the dwords of [`COUNTS`], and the records and the rows.
type NoFixedFacts = (Members, [u64; 2], bool, [i32; 5], Records);

/// `re_order_nodes` (0xaa94b0) and `process_for_resolve(false)` (0xac7e40) of the port give the facts of the original
/// for the subdiagram of the points 6 and 5, which has no fixed neighbour. Only the concentric loop and the circle
/// loop of `re_order_nodes` run. The two points are at the same distance 0.5 from the centre (10.5, 0), thus the order
/// 6, 5 stays: the probe cannot show a move of a node.
#[test]
fn re_order_nodes_with_no_fixed_neighbour_agrees() {
    let (file, seed) = NO_FIXED_NEIGHBOUR;
    let Some(original) = original_probe_of(file, seed, |locator, s, ids| {
        // SAFETY: the subdiagram is constructed. The record arrays and their counts come from it.
        unsafe {
            let result = original_steps_to_process(locator, s) != 0;
            let facts: NoFixedFacts = (
                original_members(s, ids),
                [read::<u64>(s, 288), read::<u64>(s, 296)],
                result,
                COUNTS.map(|o| read::<i32>(s, o)),
                original_records(s, ids, locator.at(0)),
            );
            facts
        }
    }) else {
        return;
    };
    let port: NoFixedFacts = port_probe_of(file, seed, |system, s| {
        let result = port_steps_to_process(system, s);
        let centre = s.size.map(|size| size.centre).expect("the sizes");
        let counts = [s.n, s.m, s.side, s.fixed_components, s.non_rigid];
        let members = port_members(system, s);
        (
            members,
            [centre.x.to_bits(), centre.y.to_bits()],
            result,
            counts,
            port_records(system, s),
        )
    });
    eprintln!("{file}: original {original:?}\n{file}: port     {port:?}");
    assert_eq!(port, original, "{file}: the steps with no fixed neighbour");
    assert_eq!(
        (original.0.g.as_slice(), original.0.fixed.len()),
        ([6, 5].as_slice(), 0)
    );
    assert_eq!(original.3, [4, 1, 4, 0, 0]);
}
