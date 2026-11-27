//! Compare the type classes of the port with the measure of the original (task B.5, part t).
//!
//! The measure: `gdb` on the `play` example, with a breakpoint at the entry of `DCM2_types_tables::erase_empty_classes`
//! (0xb35ed0, decompiled line 1570 of `prune_overconstrained`) in the first prune of the solved partition (the only
//! partition with classes, in the original and in the port). The dump walks
//! the 20 tables of the active tt (global data +272 + 8·tt): for each class the number (+96), the state (+112 → +32),
//! the g nodes of the type nodes (+80, by +16), and the bond items (+104 → +8, by +16) with the d node type (+64 → +56
//! → +236) and the number of the class at the other end (+80 → +8 → +24 → +96). The original keeps these classes
//! until the next reset, thus the hook after the first `DCM_re_evaluate` sees them in the port.
//!
//! The parts of the measure that the port does not have, and that the test thus does not compare:
//!
//! - `c8_fillet`: after the make, a rule of the prune adds a PERPENDICULAR (5) between the two fixed lines, with a bond
//!   item on each direction class (the between-fixed steps, slot 210). The port makes the classes of the make only.
//! - `c8_rectangle`: the two PARALLEL constraints merge the four direction classes into two
//!   (`DCM2_type_class::include`, 0xb3abe0), which the port does not have. The test compares the tables 1 and 2.
//!
//! The port marks these tables as not complete, and a reader of the classes panics with the name of the first case.
//! Each test compares the full list of these cases (the marks). For tables with marks, the test reads the classes
//! with the readers without the check, which only this test uses. For tables with no mark, it uses the checked
//! readers.

use std::collections::HashMap;
use std::path::Path;

use dcm_core::system::System;
use dcm_core::system::type_classes::FcState;
use dcm_oracle::Scenario;
use dcm_oracle::lists::port_g_node;
use dcm_oracle::port::{PortApp, PortRunner};

/// One class of a table: the number, the state, the scenario ids of the members, and the bond items as (the d node type,
/// the number of the class at the other end), from the head
type Row = (u32, FcState, Vec<u32>, Vec<(i32, u32)>);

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
                    (system.d_nodes[d].kind.0, other)
                })
                .collect();
            (class_c.number, class_c.state, members, items)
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

#[test]
fn the_classes_of_the_fillet_agree_with_the_original() {
    use FcState::{Fixed, Free};
    // The first `DCM_re_evaluate` is the step 25.
    let tables = port_tables("c8_fillet", 26, &[1, 2, 3]);
    let expected: Vec<Vec<Row>> = vec![
        vec![
            (1, Free, vec![5], vec![(6, 1), (6, 2)]),
            (2, Free, vec![4], vec![(6, 1), (6, 1)]),
            (3, Free, vec![3], vec![]),
        ],
        vec![
            (1, Fixed, vec![1], vec![(7, 1), (6, 2)]),
            (2, Fixed, vec![2], vec![(7, 1), (6, 1)]),
        ],
        vec![(1, Free, vec![3], vec![(7, 2), (7, 1), (6, 2), (6, 1)])],
    ];
    let (tables, marks, _) = tables;
    assert_eq!(tables, expected);
    assert_eq!(marks, FILLET_MARKS);
    let (dir, ..) = port_tables("c8_fillet", 26, &[0]);
    let dir: Vec<_> = dir[0].iter().map(|(n, s, m, _)| (*n, *s, m.clone())).collect();
    assert_eq!(
        dir,
        [(1, Fixed, vec![1]), (2, Fixed, vec![2])],
        "the items of the PERPENDICULAR are not compared"
    );
}

/// The cases that the port does not have in the tables of the fillet at the step 26
const FILLET_MARKS: [&str; 4] = [
    "verify_equal_intf_node (0xb395d0) of a constrainable internal freedom (task B.5, part t)",
    "merge_point_dependent_classes (0x27ff60) of a circle or an ellipse (task B.5, part t)",
    "detect_contradicted_directions (0x27f0f0) and tidy_perpendiculars (0xb35b00) of the direction classes (task B.5, \
     part t)",
    "update_type_classes (slot 210, 0x2802a0) of a between-fixed d node (task B.5, part t)",
];

/// The cases that the port does not have in the tables of the rectangle at the step 37
const RECTANGLE_MARKS: [&str; 3] = [
    "DCM2_type_class::include (0xb3abe0) of two classes of the kind 1 (task B.5, part t)",
    "DCM2_dir_type_class::add_perpendicular (0x2802a0) of a PERPENDICULAR (task B.5, part t)",
    "detect_contradicted_directions (0x27f0f0) and tidy_perpendiculars (0xb35b00) of the direction classes (task B.5, \
     part t)",
];

#[test]
fn the_point_and_line_classes_of_the_rectangle_agree_with_the_original() {
    use FcState::{Fixed, Free};
    // The first `DCM_re_evaluate` is the step 36.
    let tables = port_tables("c8_rectangle", 37, &[1, 2]);
    let expected: Vec<Vec<Row>> = vec![
        vec![
            (1, Fixed, vec![1], vec![(6, 3), (6, 2), (0, 4)]),
            (2, Free, vec![4], vec![(6, 2), (6, 1)]),
            (3, Free, vec![3], vec![(6, 4), (6, 1), (0, 4)]),
            (4, Free, vec![2], vec![(6, 4), (6, 3), (0, 3), (0, 1)]),
        ],
        vec![
            (1, Free, vec![7], vec![(6, 3), (6, 2)]),
            (2, Free, vec![8], vec![(6, 2), (6, 1)]),
            (3, Free, vec![5], vec![(6, 4), (6, 1)]),
            (4, Free, vec![6], vec![(6, 4), (6, 3)]),
        ],
    ];
    let (tables, marks, _) = tables;
    assert_eq!(tables, expected);
    assert_eq!(marks, RECTANGLE_MARKS);
}
