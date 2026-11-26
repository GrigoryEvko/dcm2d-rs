//! Compare `DCM2_dynamic_root_update` (0x439b20) of the two libraries on the d nodes of recorded scenarios.
//!
//! Each probe plays the first step (`add_all`) of a scenario on the two libraries. Then, for each constraint with two
//! geometries and for each case of the input matrix, a hook writes the same root fields into the d node, calls the
//! update, reads the root fields, and writes back the fields of the start. The matrix covers the circle roots, the
//! dimension roots, the flags 0x1000, 0x2000, 0x4000, and 0x8000, and the half spaces. Thus the probe measures the
//! circle arms of the flag 0x2000, the swapped centres, and the half spaces with real geometry.
//!
//! The probe also prints the root fields after `add_all` when they are different. Two known differences of the
//! port show there, and the matrix writes over the two fields:
//!
//! - The dimension roots stay [0, 0] in the port. The original writes them in `set_root_number(0)` (0x4013c0),
//!   which the port does not call (an open item of task G.5).
//! - The flag `NOT_NEGATIVE` (0x20000000) is clear in the port for a constraint with no value. The constructor of
//!   the dimension data (0x383d00) sets it.

use std::ffi::c_void;
use std::path::Path;

use dcm_oracle::lists::{RootFields, RootUpdateCalls, port_d_node, port_root_fields, write_port_root_fields};
use dcm_oracle::port::PortRunner;
use dcm_oracle::{Runner, Scenario, acquire};

/// The scenarios of the probe: circles with lines, points, and other circles.
const SCENARIOS: [&str; 6] = [
    "lines_and_circle",
    "o4_circle_circle_distance",
    "o4_tangent_circles",
    "o4_twelve_geometries",
    "k3b_tangent_circles",
    PAIRS,
];

/// The name of the scenario of this file: a distance for each order of each pair of a point, a line, and a circle,
/// two tangents of a circle and a line, and a circle in a circle. No recorded scenario has a distance with a circle
/// and a line, or a distance of two lines (`flip_line_roots`). Only `compute_half_space` of a distance reads the
/// arms of these pairs.
const PAIRS: &str = "pairs_with_circles";

/// The geometry and the constraints of [`PAIRS`]. The scenario has only the step `add_all`.
const PAIRS_JSON: &str = r#"{
  "name": "pairs_with_circles",
  "geometry": [
    {"id": 1, "point": [0.0, 0.0]},
    {"id": 2, "line": {"point": [0.0, 2.0], "direction": [1.0, 0.0]}},
    {"id": 3, "circle": {"center": [3.0, 4.0], "radius": 1.5}},
    {"id": 4, "circle": {"center": [-4.0, 1.0], "radius": 2.0}},
    {"id": 5, "line": {"point": [0.5, 0.0], "direction": [0.1, 0.9949874371066199]}},
    {"id": 6, "point": [5.0, 1.0]},
    {"id": 7, "circle": {"center": [3.5, 4.2], "radius": 0.5}},
    {"id": 8, "line": {"point": [0.0, 4.5], "direction": [1.0, 0.0]}}
  ],
  "dimensions": [
    {"id": 20, "type": "DCM_DISTANCE", "value": 1.0, "geometry": [3, 2]},
    {"id": 21, "type": "DCM_DISTANCE", "value": 1.0, "geometry": [2, 3]},
    {"id": 22, "type": "DCM_DISTANCE", "value": 1.0, "geometry": [3, 4]},
    {"id": 23, "type": "DCM_DISTANCE", "value": 1.0, "geometry": [3, 6]},
    {"id": 24, "type": "DCM_DISTANCE", "value": 1.0, "geometry": [1, 4]},
    {"id": 25, "type": "DCM_DISTANCE", "value": 1.0, "geometry": [5, 4]},
    {"id": 26, "type": "DCM_DISTANCE", "value": 1.0, "geometry": [3, 7]},
    {"id": 27, "type": "DCM_DISTANCE", "value": 1.0, "geometry": [8, 3]},
    {"id": 28, "type": "DCM_DISTANCE", "value": 1.0, "geometry": [3, 8]},
    {"id": 29, "type": "DCM_DISTANCE", "value": 1.0, "geometry": [1, 2]},
    {"id": 30, "type": "DCM_DISTANCE", "value": 1.0, "geometry": [2, 6]},
    {"id": 31, "type": "DCM_TANGENT", "geometry": [4, 5]},
    {"id": 32, "type": "DCM_TANGENT", "geometry": [5, 4]},
    {"id": 33, "type": "DCM_DISTANCE", "value": 1.0, "geometry": [2, 8]},
    {"id": 34, "type": "DCM_DISTANCE", "value": 1.0, "geometry": [8, 2]}
  ],
  "steps": [{"op": "add_all"}]
}"#;

/// The circle roots of the matrix: minimum-distance roots, and roots with the bit 0x40 and the ambiguity bits.
const CIRCLE_ROOTS: [i32; 11] = [1, 2, 3, 5, 7, 0x40, 0x41, 0x43, 0x44, 0x47, 0x60];
/// The dimension roots of the matrix.
const ROOTS: [[i32; 2]; 4] = [[1, 1], [2, 2], [2, 1], [0, 0]];
/// The flags of the matrix: each subset of 0x1000, 0x2000, 0x4000, 0x8000, and the root lock 0x800000.
const FLAG_BITS: [u32; 5] = [0x1000, 0x2000, 0x4000, 0x8000, 0x80_0000];
/// The flags that the matrix clears in the flag word of the start: the five flags, the flips 0x70000, and the flag
/// 0x200000 (a PGM loop parametric).
const CLEARED: u32 = 0xF000 | 0x7_0000 | 0x20_0000 | 0x80_0000;

/// One measured case: the scenario, the constraint id, the input, and the output.
type Case = (String, u32, RootFields, RootFields);

/// Read a scenario file, or [`PAIRS`], and keep only its first step.
fn first_step(file: &str) -> Scenario {
    if file == PAIRS {
        return Scenario::from_json(PAIRS_JSON).expect("the scenario of this file");
    }
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("scenarios")
        .join(format!("{file}.json"));
    let mut s = Scenario::read(&path).unwrap_or_else(|error| panic!("cannot read {}: {error}", path.display()));
    s.steps.truncate(1);
    s
}

/// Return the inputs of the matrix for a flag word of the start. The half spaces are 0, or each pair of 0 to 2 with
/// `with_half_spaces`. O(n) in the cases.
fn inputs(start: u32, with_half_spaces: bool) -> Vec<RootFields> {
    let base = start & !CLEARED;
    let half_spaces: Vec<[i32; 2]> = if with_half_spaces {
        (0..9).map(|i| [i / 3, i % 3]).collect()
    } else {
        vec![[0, 0]]
    };
    let mut out = Vec::new();
    for &root in &CIRCLE_ROOTS {
        for &roots in &ROOTS {
            for mask in 0..32u32 {
                let bits = (0..5)
                    .filter(|i| mask >> i & 1 != 0)
                    .fold(0, |acc, i| acc | FLAG_BITS[i]);
                for &h in &half_spaces {
                    for not_negative in [0, 0x2000_0000] {
                        out.push(RootFields {
                            circle_roots: [root, root],
                            roots,
                            half_spaces: h,
                            flags: (base & !0x2000_0000) | bits | not_negative,
                        });
                    }
                }
            }
        }
    }
    out
}

/// The constraints of a scenario with two geometries.
fn constraint_ids(s: &Scenario) -> Vec<u32> {
    s.dimensions
        .iter()
        .filter(|d| d.geometry.len() == 2)
        .map(|d| d.id)
        .collect()
}

/// The state of a constraint after `add_all`: the id, the byte g2 globals +138, and the root fields.
type Start = (u32, bool, RootFields);

/// Play the first step of `file` on the original, and return each case with the output of the original, and the
/// state of each constraint after `add_all`.
fn original_cases(
    oracle: &dcm_oracle::Oracle,
    calls: RootUpdateCalls,
    file: &str,
    with_half_spaces: bool,
) -> (Vec<Case>, Vec<Start>) {
    let s = first_step(file);
    let ids = constraint_ids(&s);
    let (_, result) = Runner::original(oracle)
        .run_with(&s, |hook| {
            let mut cases = Vec::new();
            let mut bytes = Vec::new();
            for &id in &ids {
                let d: *mut c_void = hook.node(id).expect("the d node of the original");
                // SAFETY: the node is an active d node with dimension data during the hook.
                unsafe {
                    let start = RootUpdateCalls::read(d);
                    bytes.push((id, RootUpdateCalls::root_writes(d), start));
                    for input in inputs(start.flags, with_half_spaces) {
                        RootUpdateCalls::write(d, &input);
                        calls.update(d);
                        cases.push((file.to_owned(), id, input, RootUpdateCalls::read(d)));
                    }
                    RootUpdateCalls::write(d, &start);
                }
            }
            (cases, bytes)
        })
        .expect("run the scenario on the original");
    result
}

/// Play the first step of `file` on the port, and return the output of the port for each input of `cases`.
fn port_outputs(file: &str, cases: &[Case]) -> (Vec<RootFields>, Vec<Start>) {
    let s = first_step(file);
    let ids = constraint_ids(&s);
    let (run, outputs) = PortRunner
        .run_with(&s, |system| {
            let bytes: Vec<Start> = ids
                .iter()
                .map(|&id| {
                    let d = port_d_node(system, id).expect("the d node of the port");
                    (id, system.globals.root_writes, port_root_fields(system, d))
                })
                .collect();
            let outputs = cases
                .iter()
                .map(|(_, id, input, _)| {
                    let d = port_d_node(system, *id).expect("the d node of the port");
                    let start = port_root_fields(system, d);
                    write_port_root_fields(system, d, input);
                    system.d_dynamic_root_update(d);
                    let out = port_root_fields(system, d);
                    write_port_root_fields(system, d, &start);
                    out
                })
                .collect();
            (outputs, bytes)
        })
        .expect("run the scenario on the port");
    outputs.unwrap_or_else(|| panic!("the port stopped: {:?}", run.stop))
}

/// Compare the two libraries on each scenario, and return the number of cases.
fn compare(with_half_spaces: bool) -> usize {
    let Some(oracle) = acquire().expect("open the original library") else {
        return 0;
    };
    let calls = RootUpdateCalls::load(&oracle).expect("find DCM2_dynamic_root_update");
    let mut count = 0;
    for file in SCENARIOS {
        let (cases, original_bytes) = original_cases(&oracle, calls, file, with_half_spaces);
        let (outputs, port_bytes) = port_outputs(file, &cases);
        for (original, port) in original_bytes.iter().zip(&port_bytes) {
            if original != port {
                eprintln!(
                    "{file}: the state after add_all is different\n    original {original:x?}\n    port     {port:x?}"
                );
            }
        }
        let bytes = |starts: &[Start]| starts.iter().map(|&(id, byte, _)| (id, byte)).collect::<Vec<_>>();
        assert_eq!(
            bytes(&original_bytes),
            bytes(&port_bytes),
            "{file}: the byte g2 globals +138 of each constraint"
        );
        let different: Vec<String> = cases
            .iter()
            .zip(&outputs)
            .filter(|((_, _, _, original), port)| original != *port)
            .map(|((_, id, input, original), port)| {
                format!("{id}: {input:x?}\n    original {original:x?}\n    port     {port:x?}")
            })
            .collect();
        let flipped = |f: fn(&RootFields) -> bool| cases.iter().filter(|(_, _, _, out)| f(out)).count();
        eprintln!(
            "{file}: {} cases, {} different, byte +138 {:?}, {} with a flipped circle root, {} with a \
             flipped dimension root",
            cases.len(),
            different.len(),
            bytes(&original_bytes),
            flipped(|out| out.circle_roots[0] != out.circle_roots[1]),
            flipped(|out| out.roots[0] != out.roots[1]),
        );
        assert!(
            different.is_empty(),
            "{file}: {} cases are different, the first:\n{}",
            different.len(),
            different.iter().take(8).cloned().collect::<Vec<_>>().join("\n")
        );
        count += cases.len();
    }
    count
}

/// The circle arms of the flag 0x2000, the flips 0x4000 and 0x8000, the flag 0x1000, and the swapped centres agree
/// with no half space.
#[test]
fn the_dynamic_root_update_agrees_without_half_spaces() {
    let count = compare(false);
    eprintln!("{count} cases agree");
}

/// `compute_half_space` (0x40e970) with each pair of stored half spaces, with and without the flag `NOT_NEGATIVE`,
/// agrees for the pairs of the scenarios: points, lines, and circles. The fixed pair (the same offset base) does not
/// occur in a scenario.
#[test]
fn the_dynamic_root_update_agrees_with_half_spaces() {
    let count = compare(true);
    eprintln!("{count} cases agree");
}
