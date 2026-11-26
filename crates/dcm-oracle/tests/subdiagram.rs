//! Read the subdiagram of each numeric plan node of the original, and compare its sizes and scales with the port
//! (task N.3).
//!
//! The scenario `n3_angle_lines_numerical` sets the backdoor `DCM2_set_all_numerical`. Then `resolve_more` (0x64a0a0)
//! gives each unknown node to `seek_numerical` (0x648f90). The plan gets a `DCM2_numerical_g_node` (vtable 0xdb3f90),
//! which holds its `DCM2_subdiagram` at +528. The facts of the subdiagram (notes sections 61 and 62):
//!
//! - The g records: the count at +48 and the array at +56 (144 bytes each, the g node at +128).
//! - The d records: the count at +64 and the array at +72 (88 bytes each, the d node at +0).
//! - The unknowns n (+148), the rows m (+152), the size s of the Jacobian buffer (+164), and the state (+196).
//! - The sizes S (+240) and S_o (+248), the tolerances (+272, +280), and the derivative scales (+392).
//!
//! The scenario `o4_angle_lines` has the same model. The original constructs it and makes no numeric node.

use std::collections::HashMap;
use std::ffi::c_void;
use std::path::Path;

use d3u::geom::Vec2;
use dcm_core::manager::Resolutions;
use dcm_core::numeric::scales::{DerivativeScales, subdiagram_size};
use dcm_core::system::prepare::Box2;
use dcm_oracle::lists::{PartitionSteps, original_partitions};
use dcm_oracle::{Runner, Scenario, acquire};

/// The vtable of `DCM2_numerical_g_node` in a node: the symbol 0xdb3f80 and 16.
const NUMERICAL_G_NODE_VTABLE: usize = 0xdb3f90;

/// Read a value of type `T` at `base + offset`.
///
/// # Safety
///
/// `base + offset` must be readable for `T`.
unsafe fn read<T: Copy>(base: *const u8, offset: usize) -> T {
    // SAFETY: the caller guarantees the field.
    unsafe { base.add(offset).cast::<T>().read_unaligned() }
}

/// The facts of one subdiagram of the original.
#[derive(Debug)]
struct Facts {
    /// The scenario id of each g record, in the order of the array
    g: Vec<Option<u32>>,
    /// The scenario id of each d record, in the order of the array
    d: Vec<Option<u32>>,
    /// n (+148), m (+152), s (+164), and the state (+196)
    counts: [i32; 4],
    /// S (+240), S_o (+248), a_lin (+272), and a_ang (+280)
    sizes: [f64; 4],
    /// The five derivative scales (+400 to +432)
    scales: [f64; 5],
    /// The linear, angular, and relative resolutions (manager globals +88, +96, +104)
    resolutions: [f64; 3],
    /// The linear accuracy (g2 globals +88)
    linear_accuracy: f64,
    /// The bytes of [`FLAG_BYTES`]
    flags: [u8; FLAG_BYTES.len()],
    /// The dwords of [`FLAG_DWORDS`]
    dwords: [i32; FLAG_DWORDS.len()],
    /// The scenario id of each record of the third array (the count at +80, the array at +88, 144 bytes each, the g
    /// node at +128)
    third: Vec<Option<u32>>,
    /// The counter at +2368 of the object at +2696 of the system: only the trial path of `resolvable` adds m to it
    counter: i64,
}

/// The flag bytes of a subdiagram that `resolvable` (0xaca400) reads or writes: +144 (a numerically singular member),
/// +176 (the constructor flag), +192, +356 (a minimum), +357, +364, +366 (`quick_resolvable` was true), +372 (linear
/// inequalities), +374 and +375 (from the parameter bytes 2 and 0), and +377.
const FLAG_BYTES: [usize; 11] = [144, 176, 192, 356, 357, 364, 366, 372, 374, 375, 377];

/// The dwords of a subdiagram: the g count (+48), the d count (+64), the third count (+80), the h count (+96), +168,
/// +172, and the degree of singularity (+2608).
const FLAG_DWORDS: [usize; 7] = [48, 64, 80, 96, 168, 172, 2608];

/// Return the facts of each numeric node in the resolved list of each partition, and the ids of the resolved list
/// from the head (0 for a node with no id). O(n).
///
/// # Safety
///
/// `ds` must be an active system of the original.
unsafe fn numeric_nodes(ds: *mut c_void, ids: &HashMap<usize, u32>, base: usize) -> (Vec<u32>, Vec<Facts>) {
    let mut resolved = Vec::new();
    let mut facts = Vec::new();
    // SAFETY: the system is active. Each list and node pointer comes from the live structures of the original.
    unsafe {
        for p in original_partitions(ds) {
            let list: *const u8 = read(p.cast(), 72);
            let head: *const u8 = read(list, 8);
            let mut node = head;
            while !node.is_null() {
                resolved.push(ids.get(&node.addr()).copied().unwrap_or(0));
                if read::<usize>(node, 0) - base == NUMERICAL_G_NODE_VTABLE {
                    let s: *const u8 = read(node, 528);
                    let records = |count: usize, array: usize, size: usize, at: usize| -> Vec<Option<u32>> {
                        let n = usize::try_from(read::<i32>(s, count)).unwrap_or(0);
                        let a: *const u8 = read(s, array);
                        (0..n)
                            .map(|i| ids.get(&read::<usize>(a, size * i + at)).copied())
                            .collect()
                    };
                    let manager: *const u8 = read(s, 8);
                    let g2: *const u8 = read(s, 16);
                    facts.push(Facts {
                        g: records(48, 56, 144, 128),
                        d: records(64, 72, 88, 0),
                        counts: [148, 152, 164, 196].map(|o| read(s, o)),
                        sizes: [240, 248, 272, 280].map(|o| read(s, o)),
                        scales: [400, 408, 416, 424, 432].map(|o| read(s, o)),
                        resolutions: [88, 96, 104].map(|o| read(manager, o)),
                        linear_accuracy: read(g2, 88),
                        flags: FLAG_BYTES.map(|o| read(s, o)),
                        dwords: FLAG_DWORDS.map(|o| read(s, o)),
                        third: records(80, 88, 144, 128),
                        counter: read(read::<*const u8>(read::<*const u8>(s, 32), 2696), 2368),
                    });
                }
                node = read(node, 16);
                if node == head {
                    break;
                }
            }
        }
    }
    (resolved, facts)
}

/// The first `re_evaluate` of `n3_angle_lines_numerical` makes one subdiagram of the line 2 and the point 3. The port
/// gives the same sizes and scales from the box of the members and the linear accuracy of the original.
#[test]
fn the_subdiagram_of_the_angle_lines() {
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("scenarios/n3_angle_lines_numerical.json");
    let mut scenario = Scenario::read(&path).expect("read the scenario");
    scenario.steps.truncate(4);
    let base = oracle.base();
    let (_, (resolved, facts)) = Runner::original(&oracle)
        .run_with(&scenario, |hook| {
            let ids: HashMap<usize, u32> = scenario
                .geometry
                .iter()
                .map(|g| g.id)
                .chain(scenario.dimensions.iter().map(|d| d.id))
                .filter_map(|id| hook.node(id).map(|node| (node.addr(), id)))
                .collect();
            // SAFETY: the system is active during the hook.
            unsafe { numeric_nodes(hook.ds().cast(), &ids, base) }
        })
        .expect("run the scenario on the original");
    eprintln!("resolved {resolved:?}\n{facts:#?}");
    // The plan: the numeric node resolves first (the tail of the list). The fixed nodes stay unresolved.
    assert_eq!(resolved, [2, 3, 0]);
    assert_eq!(facts.len(), 1);
    let f = &facts[0];
    assert_eq!(f.g, [Some(3), Some(2)]);
    assert_eq!(f.d, [Some(11), Some(14), Some(12), Some(10)]);
    assert_eq!(f.counts, [4, 4, 4, 1]);
    // The port: the member point 3 (1, 1) and the fixed point 4 (0, 0) give the box. The lines add nothing.
    let r = Resolutions::calculate(1.0e-8, 1000.0);
    assert_eq!(
        [r.linear, r.angular, r.relative].map(f64::to_bits),
        f.resolutions.map(f64::to_bits)
    );
    let mut bbox = Box2::UNSET;
    bbox.add(Vec2::new(1.0, 1.0));
    bbox.add(Vec2::new(0.0, 0.0));
    let size = subdiagram_size(&r, f.linear_accuracy, bbox);
    assert_eq!(size.size.to_bits(), f.sizes[0].to_bits());
    assert_eq!(size.size_origin.to_bits(), f.sizes[1].to_bits());
    let scales = DerivativeScales::of_size(size.size);
    assert_eq!(scales.scales.map(f64::to_bits), f.scales.map(f64::to_bits));
    // `initialise_accuracies` (0x75cae0): a_lin = E·S_o, and a_ang = a_lin without "use best code".
    assert_eq!(f.sizes[2].to_bits(), (r.relative * size.size_origin).to_bits());
    assert_eq!(f.sizes[3].to_bits(), f.sizes[2].to_bits());
}

/// Play the steps of a numeric scenario before its first `re_evaluate` on the original. Then do the steps of the first
/// solve through `resolve_geometries` (`partition`, `prepare(6)`, and `resolve_geometries`), which stops before the
/// compute stage, and return the resolved ids and the facts of each numeric node.
fn after_resolve(file: &str) -> Option<(Vec<u32>, Vec<Facts>)> {
    let oracle = acquire().expect("open the original library")?;
    let functions = PartitionSteps::load(&oracle).expect("find the partition steps of the original");
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join(format!("scenarios/{file}.json"));
    let mut scenario = Scenario::read(&path).expect("read the scenario");
    scenario.steps.truncate(3);
    let base = oracle.base();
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
            // SAFETY: the system and its run are active during the hook.
            unsafe {
                assert!(functions.partition(ds));
                for p in original_partitions(ds).into_iter().rev() {
                    assert!(functions.prepare(p, 6, false));
                    functions.resolve_geometries(p);
                }
                let out = numeric_nodes(ds, &ids, base);
                // Refer to the module text of `tests/lists.rs`.
                functions.prepare_for_delete(ds);
                out
            }
        })
        .expect("run the scenario on the original");
    Some(out)
}

/// The subdiagram of each numeric scenario at the end of the resolve stage, before the compute stage.
#[test]
fn the_subdiagram_after_the_resolve_stage() {
    for file in ["n3_angle_lines_numerical", "n3_angle_lines_numerical_free"] {
        let Some((resolved, facts)) = after_resolve(file) else {
            return;
        };
        eprintln!("{file}: resolved {resolved:?}\n{facts:?}");
        assert_eq!(resolved, [2, 3, 0], "{file}");
        let f = &facts[0];
        assert_eq!(f.g, [Some(3), Some(2)], "{file}");
        assert_eq!(f.d, [Some(11), Some(14), Some(12), Some(10)], "{file}");
        assert_eq!(f.third, [Some(4), Some(1)], "{file}");
        assert_eq!(f.counts, [4, 4, 4, 1], "{file}");
        // +192 is 1, +366 is 0 (`quick_resolvable` was false), and +374 and +375 are 1 (the parameter bytes 2 and 0).
        assert_eq!(f.flags, [0, 0, 1, 0, 0, 0, 0, 0, 1, 1, 0], "{file}");
        // +168 is 4 (the dword 42 that the test before `globally_overconstrained` reads).
        assert_eq!(f.dwords, [2, 4, 2, 0, 4, 0, 0], "{file}");
        // The trial path of `resolvable` (after `quick_resolvable`) adds m = 4 to the counter.
        assert_eq!(f.counter, 4, "{file}");
        // `initialise_accuracies` runs in `resolvable`: a_lin = E·S_o.
        assert_eq!(
            f.sizes[2].to_bits(),
            (f.resolutions[2] * f.sizes[1]).to_bits(),
            "{file}"
        );
    }
}
