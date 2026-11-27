//! Compare the type classes of the port with the measure of the original (task B.5, parts t and u).
//!
//! The measure: `gdb` on the `play` example. The tables of the solved partition (the only partition with classes, in
//! the original and in the port) come from the first hit of `DCM2_types_tables::erase_empty_classes` (0xb35ed0,
//! `rdi`). The dump is at the first `DCM_status_g`, `DCM_status_d`, or `DCM_status_r` after the first
//! `DCM_re_evaluate`: the same point as the hook of the port, after the last step of the test. The dump walks the 20
//! tables of the active tt (global data +272 + 8·tt): for each class the number (+96), the state (+112 → +32), the
//! perpendicular class of a direction class (+120 → +96), the g nodes of the type nodes (+80, by +16), the count of
//! the active bond items (+104 → +16), and the bond items (+104 → +8, by +16) with the d node type (+64 → +56 →
//! +236), the number of the class at the other end (+80 → +8 → +24 → +96), and the passive state (+52).
//!
//! The resolve makes items passive after the prune (`DCM2_h_node::passify`, 0x61db80), thus the sequence of the items
//! at the hook is not the sequence of the make.
//!
//! The port marks the tables that are not complete, and a reader of the classes panics with the name of the first
//! case. Each test compares the full list of these cases (the marks). For tables with marks, the test reads the
//! classes with the readers without the check, which only this test uses. For tables with no mark, it uses the
//! checked readers.

use std::collections::HashMap;
use std::path::Path;

use dcm_core::system::System;
use dcm_core::system::type_classes::FcState;
use dcm_oracle::Scenario;
use dcm_oracle::lists::port_g_node;
use dcm_oracle::port::{PortApp, PortRunner};

/// One class of a table, as the dump of the original gives it
#[derive(Clone, PartialEq, Eq, Debug)]
struct Row {
    /// The number of the class (+96)
    number: u32,
    /// The state (+112 → +32)
    state: FcState,
    /// The number of the perpendicular class of a direction class (+120 → +96), or 0
    perpendicular: u32,
    /// The scenario ids of the members, from the head
    members: Vec<u32>,
    /// The count of the active bond items (+104 → +16)
    active: i32,
    /// The bond items from the head: the d node type, the number of the class at the other end, and the passive state
    items: Vec<(i32, u32, bool)>,
}

/// Make a [`Row`].
fn row(
    number: u32,
    state: FcState,
    perpendicular: u32,
    members: &[u32],
    active: i32,
    items: &[(i32, u32, bool)],
) -> Row {
    Row {
        number,
        state,
        perpendicular,
        members: members.to_vec(),
        active,
        items: items.to_vec(),
    }
}

/// Read the scenario `file`, and keep its first `steps` steps.
fn scenario(file: &str, steps: usize) -> Scenario {
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("scenarios")
        .join(format!("{file}.json"));
    let mut s = Scenario::read(&path).unwrap_or_else(|error| panic!("cannot read {}: {error}", path.display()));
    s.steps.truncate(steps);
    s
}

/// The rows of the table `index` of the partition `p` of the port, with the tt 0. With no mark in the tables, the rows
/// come from the checked readers. With a mark, they come from the readers without the check, which only this test
/// uses: the test then compares the parts of the classes that the port has. O(k·b) for k classes and b items.
fn port_rows(
    system: &System<PortApp>,
    ids: &HashMap<dcm_core::model::arena::Id<dcm_core::system::nodes::GNode>, u32>,
    p: dcm_core::model::arena::Id<dcm_core::system::Partition>,
    index: usize,
) -> Vec<Row> {
    let tc = &system.type_classes;
    let checked = tc.marks(p, 0).is_empty();
    let classes = if checked {
        tc.classes_of(p, 0, index)
    } else {
        tc.classes_of_unchecked(p, 0, index)
    };
    let class = |c| {
        if checked { tc.class(c) } else { tc.class_unchecked(c) }
    };
    let item = |t| {
        if checked { tc.item(t) } else { tc.item_unchecked(t) }
    };
    classes
        .into_iter()
        .map(|c| {
            let class_c = class(c);
            let members = class_c.members.iter().map(|g| ids[g]).collect();
            let items = class_c
                .items
                .iter()
                .map(|&t| {
                    let x = item(t).expect("an item of a class");
                    let d = system.bonds[x.bond].d_node;
                    let other = x.partner.and_then(item).map_or(0, |y| class(y.class).number);
                    (system.d_nodes[d].kind.0, other, x.passive)
                })
                .collect();
            let perpendicular = class_c
                .perpendicular
                .filter(|_| index == 0)
                .map_or(0, |q| class(q).number);
            Row {
                number: class_c.number,
                state: class_c.state,
                perpendicular,
                members,
                active: class_c.active_items,
                items,
            }
        })
        .collect()
}

/// Play the first `steps` steps of `file` on the port. Return the rows of the tables `indices` of the partition that
/// has classes, the marks of its tables (the cases that the port does not have), and the census of the full run
/// ([`dcm_core::system::type_classes::TypeClasses::census`]).
fn port_tables(file: &str, steps: usize, indices: &[usize]) -> (Vec<Vec<Row>>, Vec<String>, Vec<String>) {
    let s = scenario(file, steps);
    let geometry: Vec<u32> = s.geometry.iter().map(|g| g.id).collect();
    let (run, rows) = PortRunner
        .run_with(&s, |system| {
            let ids = geometry
                .iter()
                .filter_map(|&id| port_g_node(system, id).map(|g| (g, id)))
                .collect::<HashMap<_, _>>();
            let tc = &system.type_classes;
            let with_classes: Vec<_> = system
                .partition_list
                .iter()
                .copied()
                .filter(|&p| (1..3).any(|i| !tc.classes_of_unchecked(p, 0, i).is_empty()))
                .collect();
            assert!(
                with_classes.len() <= 1,
                "one partition has the classes: {with_classes:?}"
            );
            let Some(&p) = with_classes.first() else {
                return (Vec::new(), Vec::new(), tc.census().to_vec());
            };
            let rows = indices.iter().map(|&i| port_rows(system, &ids, p, i)).collect();
            (rows, tc.marks(p, 0).to_vec(), tc.census().to_vec())
        })
        .expect("run the scenario on the port");
    rows.unwrap_or_else(|| panic!("the port stopped: {:?}", run.stop))
}

/// The indices of the tables that have classes in the two scenarios
const TABLES: [usize; 4] = [0, 1, 2, 3];

#[test]
fn the_classes_of_the_fillet_agree_with_the_original() {
    use FcState::{Fixed, Free};
    const T: bool = true;
    const F: bool = false;
    // The first `DCM_re_evaluate` is the step 25. Measured at the hook (refer to the module text).
    let (tables, marks, _) = port_tables("c8_fillet", 26, &TABLES);
    let expected: Vec<Vec<Row>> = vec![
        vec![
            row(1, Fixed, 2, &[1], 1, &[(5, 2, F)]),
            row(2, Fixed, 1, &[2], 0, &[(5, 1, T)]),
        ],
        vec![
            row(1, Free, 0, &[5], 2, &[(6, 2, F), (6, 1, F)]),
            row(2, Free, 0, &[4], 2, &[(6, 1, F), (6, 1, F)]),
            row(3, Free, 0, &[3], 0, &[]),
        ],
        vec![
            row(1, Fixed, 0, &[1], 0, &[(6, 2, T), (7, 1, T)]),
            row(2, Fixed, 0, &[2], 0, &[(6, 1, T), (7, 1, T)]),
        ],
        vec![row(1, Free, 0, &[3], 2, &[(7, 2, F), (7, 1, F), (6, 1, T), (6, 2, T)])],
    ];
    assert_eq!(marks, FILLET_MARKS);
    // The port does not have the PERPENDICULAR of the between-fixed steps (the last mark): the table 0 of the port
    // has the two classes with no item and no perpendicular link.
    let without_perpendicular: Vec<Row> = expected[0]
        .iter()
        .map(|r| row(r.number, r.state, 0, &r.members, 0, &[]))
        .collect();
    assert_eq!(tables[0], without_perpendicular, "the table 0");
    for (i, (port, original)) in tables.iter().zip(&expected).enumerate().skip(1) {
        assert_eq!(port, original, "the table {i}");
    }
}

/// The cases that the port does not have in the tables of the fillet at the step 26
const FILLET_MARKS: [&str; 3] = [
    "verify_equal_intf_node (0xb395d0) of a constrainable internal freedom (task B.5, part t)",
    "merge_point_dependent_classes (0x27ff60) of a circle or an ellipse (task B.5, part t)",
    "update_type_classes (slot 210, 0x2802a0) of a between-fixed d node (task B.5, part t)",
];

/// The cases that the port does not have in the tables of the rectangle at the step 37
const RECTANGLE_MARKS: [&str; 0] = [];

#[test]
fn the_classes_of_the_rectangle_agree_with_the_original() {
    use FcState::{Fixed, Free};
    const T: bool = true;
    const F: bool = false;
    // The first `DCM_re_evaluate` is the step 36. Measured at the hook (refer to the module text). The two PARALLEL
    // merge the four direction classes into two (`include`: the class 1 includes 3, and the class 2 includes 4, the
    // two with `can_be_merged` and `satisfied` true).
    let (tables, marks, _) = port_tables("c8_rectangle", 37, &TABLES);
    let expected: Vec<Vec<Row>> = vec![
        vec![
            row(1, Free, 2, &[5, 7], 0, &[(5, 2, T)]),
            row(2, Free, 1, &[6, 8], 1, &[(5, 1, F)]),
        ],
        vec![
            row(1, Fixed, 0, &[1], 0, &[(6, 2, T), (0, 4, T), (6, 3, T)]),
            row(2, Free, 0, &[4], 2, &[(6, 1, F), (6, 2, F)]),
            row(3, Free, 0, &[3], 2, &[(6, 4, F), (0, 4, F), (6, 1, T)]),
            row(4, Free, 0, &[2], 2, &[(6, 3, F), (0, 1, F), (0, 3, T), (6, 4, T)]),
        ],
        vec![
            row(1, Free, 0, &[7], 1, &[(6, 3, F), (6, 2, T)]),
            row(2, Free, 0, &[8], 1, &[(6, 1, F), (6, 2, T)]),
            row(3, Free, 0, &[5], 1, &[(6, 1, F), (6, 4, T)]),
            row(4, Free, 0, &[6], 1, &[(6, 4, F), (6, 3, T)]),
        ],
        vec![],
    ];
    assert_eq!(marks, RECTANGLE_MARKS);
    for (i, (port, original)) in tables.iter().zip(&expected).enumerate() {
        assert_eq!(port, original, "the table {i}");
    }
}
