//! Play the PGM interface (task C.1lp) on the original: a rectangle with a loop area and a loop centroid, the
//! profile manager of the application, a solve, the queries, a new area, and a debug transmit. The port does the setup
//! and the adds of the loops (task C.1ls), and stops at the resolvable test of the first hub (task C.1ma) with its
//! named cause. If the original
//! is missing, the test stops with no error.

use dcm_oracle::log::{Entry, Value};
use dcm_oracle::port::{PortRunner, REGISTRATION};
use dcm_oracle::{Runner, Scenario, acquire};

/// The rectangle, its two loop dimensions, and the steps.
const SCENARIO: &str = r#"{
  "name": "c1lp_pgm_rectangle",
  "geometry": [
    {"id": 1, "point": [0.0, 0.0]},
    {"id": 2, "point": [4.0, 0.0]},
    {"id": 3, "point": [4.0, 2.0]},
    {"id": 4, "point": [0.0, 2.0]},
    {"id": 5, "line": {"point": [0.0, 0.0], "direction": [1.0, 0.0]}},
    {"id": 6, "line": {"point": [4.0, 0.0], "direction": [0.0, 1.0]}},
    {"id": 7, "line": {"point": [4.0, 2.0], "direction": [-1.0, 0.0]}},
    {"id": 8, "line": {"point": [0.0, 2.0], "direction": [0.0, -1.0]}},
    {"id": 9, "point": [2.1, 1.1]}
  ],
  "dimensions": [
    {"id": 41, "type": "DCM_COINCIDENT", "geometry": [5, 1]},
    {"id": 42, "type": "DCM_COINCIDENT", "geometry": [5, 2]},
    {"id": 43, "type": "DCM_COINCIDENT", "geometry": [6, 2]},
    {"id": 44, "type": "DCM_COINCIDENT", "geometry": [6, 3]},
    {"id": 45, "type": "DCM_COINCIDENT", "geometry": [7, 3]},
    {"id": 46, "type": "DCM_COINCIDENT", "geometry": [7, 4]},
    {"id": 47, "type": "DCM_COINCIDENT", "geometry": [8, 4]},
    {"id": 48, "type": "DCM_COINCIDENT", "geometry": [8, 1]},
    {"id": 49, "type": "DCM_PERPENDICULAR", "geometry": [5, 6]},
    {"id": 50, "type": "DCM_PERPENDICULAR", "geometry": [6, 7]},
    {"id": 51, "type": "DCM_PERPENDICULAR", "geometry": [7, 8]}
  ],
  "loops": [
    {"id": 30, "type": "area", "value": 12.0, "edges": [
      {"curve": 5, "start": 1, "end": 2, "sense": true, "coedge": 101},
      {"curve": 6, "start": 2, "end": 3, "sense": true, "coedge": 102},
      {"curve": 7, "start": 3, "end": 4, "sense": true, "coedge": 103},
      {"curve": 8, "start": 4, "end": 1, "sense": true, "coedge": 104}]},
    {"id": 32, "type": "centroid", "centroid": 9, "edges": [
      {"curve": 5, "start": 1, "end": 2, "sense": true, "coedge": 111},
      {"curve": 6, "start": 2, "end": 3, "sense": true, "coedge": 112},
      {"curve": 7, "start": 3, "end": 4, "sense": true, "coedge": 113},
      {"curve": 8, "start": 4, "end": 1, "sense": true, "coedge": 114}]}
  ],
  "steps": [
    {"op": "add_all"},
    {"op": "fix", "id": 1},
    {"op": "fix", "id": 5},
    {"op": "pgm_setup"},
    {"op": "pgm", "slot": 14, "args": [{"app": 30}]},
    {"op": "pgm", "slot": 18, "args": [{"node": 30}, {"int": 1}, {"int": 0}, {"int": 0},
      {"bools": [true, true, true, true]}, {"nodes": [1, 2, 3, 4]}, {"nodes": [2, 3, 4, 1]}, {"nodes": [5, 6, 7, 8]},
      {"apps": [101, 102, 103, 104]}]},
    {"op": "pgm", "slot": 15, "args": [{"app": 32}, {"node": 9}]},
    {"op": "pgm", "slot": 18, "args": [{"node": 32}, {"int": 1}, {"int": 0}, {"int": 0},
      {"bools": [true, true, true, true]}, {"nodes": [1, 2, 3, 4]}, {"nodes": [2, 3, 4, 1]}, {"nodes": [5, 6, 7, 8]},
      {"apps": [111, 112, 113, 114]}]},
    {"op": "evaluate"},
    {"op": "pgm", "slot": 16, "args": [{"node": 30}]},
    {"op": "pgm", "slot": 131, "args": [{"node": 30}]},
    {"op": "pgm", "slot": 140, "args": [{"node": 3}]},
    {"op": "pgm", "slot": 172, "args": [{"node": 3}]},
    {"op": "pgm", "slot": 195, "args": [{"node": 3}]},
    {"op": "pgm", "slot": 156, "args": [{"int": 16}]},
    {"op": "pgm", "slot": 4},
    {"op": "pgm", "slot": 219},
    {"op": "set_value", "id": 30, "value": 10.0},
    {"op": "pgm", "slot": 116, "args": [{"node": 30}]},
    {"op": "re_evaluate"},
    {"op": "pgm", "slot": 16, "args": [{"node": 30}]},
    {"op": "debug_xmit"},
    {"op": "snapshot"}
  ]
}"#;

/// Return the values of the outputs of the last return of the slot `name`.
fn last_out<'a>(entries: &'a [Entry], name: &str) -> &'a [Value] {
    entries
        .iter()
        .rev()
        .find_map(|entry| match entry {
            Entry::Return { name: n, out, .. } if n == name => Some(out.as_slice()),
            _ => None,
        })
        .unwrap_or_else(|| panic!("the log has no return of {name}"))
}

#[test]
fn the_original_solves_the_loop_area_with_the_profile_manager() {
    let scenario = Scenario::from_json(SCENARIO).expect("a correct scenario");
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    let log = Runner::original(&oracle)
        .run(&scenario)
        .expect("run the scenario on the original");
    assert_eq!(log.errors().count(), 0, "the log has errors:\n{log}");
    let entries = &log.entries;
    let value = last_out(entries, "itf.16 get_loop_d_value");
    let [Value::Doubles(area)] = value else {
        panic!("the loop value is {value:?}");
    };
    assert!((area[0].value() - 10.0).abs() < 1e-9, "the area is {area:?}");
    for name in ["pgm.98", "pgm.5", "pgm.110", "pgm.2"] {
        assert!(log.callbacks_named(name).count() > 0, "no callback {name}");
    }
    assert!(
        entries
            .iter()
            .any(|entry| matches!(entry, Entry::Call { name, .. } if name == "itf.205 transmit_tag"))
    );
    let port = PortRunner.run(&scenario).expect("run the scenario on the port");
    let stop = port
        .stop
        .as_ref()
        .expect("the port stops at the debug transmit of the PGM");
    assert_eq!((stop.index, stop.op), (21, "debug_xmit"));
    // The hub of each loop has a rim of lines with coincident end points: the dependee solver of the hub resolves its
    // copies, and the resolve of the hub follows. The hub has no isotropic and no anisotropic resolve, thus it goes
    // into a subdiagram with a loop row (`DCM2_pgm_loop_dimension_row`). The compute moves the centroid point (the
    // spoke of the type 81) with the line integrals of the edges (0x838c00). The solve and the queries `transform`
    // (slot 195), `list_g_nodes` (156), `enquire_resolutions` (4), and `entry_function` (219) agree, and the port
    // stops at the debug transmit file with a profile manager, whose PGM parts have no port.
    assert!(stop.cause.contains("0x694160"), "{}", stop.cause);
    // The setup, the adds of the loops, and their edges give the entries of the original.
    let before = |entries: &[Entry]| -> Vec<Entry> {
        entries
            .iter()
            .take_while(|entry| !matches!(entry, Entry::Call { name, .. } if name == "DCM_evaluate"))
            .filter(
                |entry| !matches!(entry, Entry::Call { name, .. } | Entry::Return { name, .. } if name == REGISTRATION),
            )
            .cloned()
            .collect()
    };
    assert_eq!(before(&port.log.entries), before(entries));
}
