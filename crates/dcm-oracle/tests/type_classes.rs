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

/// One direction alignment class of the tt 0: the number (+96), the scenario ids of the members from the head with
/// their offsets (the node +64), and the byte +100 (`set_not_resolvable`)
type AlignmentRow = (u32, Vec<(u32, i32)>, bool);

/// One internal freedom of the tt 0: the number (+212), the state (+104), the scalar type (+208), and the scenario id,
/// the index (+64), and the dimension type (+68) of each equal intf node from the head (the list +200)
type FreedomRow = (i32, FcState, i32, Vec<(u32, usize, i32)>);

/// The classes of the port at the hook: the rows of the tables, the marks, the census, the direction alignment
/// classes, and the internal freedoms
type PortTables = (
    Vec<Vec<Row>>,
    Vec<String>,
    Vec<String>,
    Vec<AlignmentRow>,
    Vec<FreedomRow>,
);

/// Play the first `steps` steps of `file` on the port. Return the rows of the tables `indices` of the partition that
/// has classes, the marks of its tables (the cases that the port does not have), the census of the full run
/// ([`dcm_core::system::type_classes::TypeClasses::census`]), and the direction alignment classes of that partition.
fn port_tables(file: &str, steps: usize, indices: &[usize]) -> PortTables {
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
                return (Vec::new(), Vec::new(), tc.census().to_vec(), Vec::new(), Vec::new());
            };
            let freedoms = if tc.marks(p, 0).is_empty() {
                tc.internal_freedoms_of(p, 0)
            } else {
                tc.internal_freedoms_unchecked(p, 0)
            };
            let freedoms = freedoms
                .into_iter()
                .map(|f| {
                    let nodes = f.members.iter().map(|m| (ids[&m.g], m.index, m.dim)).collect();
                    (f.number, f.state, f.scalar, nodes)
                })
                .collect();
            let rows = indices.iter().map(|&i| port_rows(system, &ids, p, i)).collect();
            let alignment = tc
                .alignment_classes_unchecked(p, 0)
                .into_iter()
                .map(|(c, nodes)| {
                    let members = c.members.iter().zip(&nodes).map(|(g, n)| (ids[g], n.offset)).collect();
                    (c.number, members, c.not_resolvable)
                })
                .collect();
            (rows, tc.marks(p, 0).to_vec(), tc.census().to_vec(), alignment, freedoms)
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
    let (tables, marks, _, alignment, freedoms) = port_tables("c8_fillet", 26, &TABLES);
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
    // The table 0: a rule of the prune adds a PERPENDICULAR between the two fixed lines (the between-fixed steps,
    // slot 210 of the new d node). It gets a bond item in each direction class and links the two classes.
    for (i, (port, original)) in tables.iter().zip(&expected).enumerate() {
        assert_eq!(port, original, "the table {i}");
    }
    // The direction alignment classes, measured with `gdb` (0x3b8de0, 0x27c5a0, 0x3b8c90, 0x3b8d90): the lines 1 and
    // 2 get the classes 1 and 2. The between-fixed PERPENDICULAR has the alignment 4 (CLOCKWISE), and its first bond is
    // at the line 2: `include(class 2, class 1, 1)`. Then `erase_empty_classes` erases the class 1.
    assert_eq!(alignment, [(2, vec![(2, 0), (1, 1)], false)]);
    // The internal freedoms, measured with `gdb` at the same hook (the internal freedom table +248 of the partition
    // of the circle, the list of the tt 0): one internal freedom with the number 1 (the last number of the list is 1),
    // the state 1 (`partially_define` of the RADIUS of the circle), the scalar type 0, and one equal intf node of the
    // circle 3 with the index 0 and the dimension type 3. The list of the tt 1 is empty.
    assert_eq!(freedoms, [(1, FcState::PartiallyDefined, 0, vec![(3, 0, 3)])]);
}

/// The cases that the port does not have in the tables of the fillet at the step 26
const FILLET_MARKS: [&str; 0] = [];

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
    let (tables, marks, _, alignment, freedoms) = port_tables("c8_rectangle", 37, &TABLES);
    assert_eq!(freedoms, [], "the rectangle has no circle");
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
    // Measured with `gdb`: four alignment classes, and the two PARALLEL and the PERPENDICULAR have the alignment 0, thus
    // `update_direction_alignment` does no include. `DCM2_g_type_class_data::create_new_type_classes` (0xb392e0) makes
    // the alignment class of a line after its direction class, thus the classes 1 to 4 have the lines of the
    // direction classes 1 to 4 before the merges: 7, 8, 5, and 6 (an include puts the members of `a1` at the head).
    let alone = |number: u32, id: u32| (number, vec![(id, 0)], false);
    assert_eq!(alignment, [alone(1, 7), alone(2, 8), alone(3, 5), alone(4, 6)]);
}

/// Play all the steps of `file` on the port, and return the census
/// ([`dcm_core::system::type_classes::TypeClasses::census`]) after the last step that the port completes: each
/// different case of the make that the port does not have, from the start of the system. A step where the port stops
/// does not count. O(s·m) for s steps and m cases, plus the steps.
fn census(file: &str) -> Vec<String> {
    let s = scenario(file, usize::MAX);
    let mut last = Vec::new();
    PortRunner
        .run_with_steps(
            &s,
            |_, system| {
                if system.type_classes.census().len() != last.len() {
                    last = system.type_classes.census().to_vec();
                }
            },
            |_| (),
        )
        .expect("run the scenario on the port");
    last
}

/// The six COMSOL scenarios with circles, and the cases of the make that the port does not have in each one, up to
/// the step where the port stops.
///
/// The variable g node (type 13) of `x2_comsol_fillet` showed after the merge of the local subdiagram with a variable
/// (task N.3, part v), which moved the stop of the scenario from step 1135 to step 1481. The scalar class of a
/// variable g node (`DCM2_scalar_type_class_data::make_new_type_class`, 0x614b40, task B.2, part f) removed that mark,
/// and the incremental prepare of the equations of the same task lets the scenario do all its steps.
///
/// `undesirable_circle_resolve` (0x913d70, task G.7, part u) moved the stop of `x2_comsol_circles` past step 896. In the
/// steps after it, the make merges two geometry freedoms that are both defined or both fixed, as in `x2_comsol_points`.
///
/// The artificially fixed points of a 2D pattern (`fix_g_nodes`, 0xb42a30, task K.3, part f) moved the stop of
/// `x2_comsol_pattern` from step 801 to step 1219. A step from step 801 to the stop has the same merge case as
/// `x2_comsol_circles`. The first step with the mark is not measured.
///
/// The pruned PARALLEL of `DCM2_pre_resolve_general` with an aligned parallel (`search_for_pp_aligned`, 0x8606d0, task
/// B.4, part s) moved the stop of `x2_comsol_mirror` from step 1198 to step 1441. A step from step 1198 to the stop has
/// the same merge case as `x2_comsol_circles`. The first step with the mark is not measured.
///
/// The compare of two fixed direction classes (`DCM2_geo_2d::identical` of two `DCM2_dir_2d`, task B.5, part u) removed
/// the mark of `x2_comsol_mirror` and `x2_comsol_points`. `x2_comsol_circles` and `x2_comsol_pattern` also merge two
/// fixed line classes (a `DCM2_ray_2d`), which keep the mark.
const COMSOL_CENSUS: [(&str, &[&str]); 6] = [
    ("x2_comsol_model1", &[]),
    ("x2_comsol_fillet", &[]),
    ("x2_comsol_mirror", &[]),
    (
        "x2_comsol_circles",
        &["DCM2_geo_2d::identical of DCM2_constrained_geometry::can_be_merged (0x3033e0) (task B.5, part u)"],
    ),
    ("x2_comsol_points", &[]),
    (
        "x2_comsol_pattern",
        &["DCM2_geo_2d::identical of DCM2_constrained_geometry::can_be_merged (0x3033e0) (task B.5, part u)"],
    ),
];

#[test]
fn the_census_of_the_comsol_scenarios_with_circles() {
    let found: Vec<(&str, Vec<String>)> = COMSOL_CENSUS.iter().map(|&(file, _)| (file, census(file))).collect();
    let expected: Vec<(&str, Vec<String>)> = COMSOL_CENSUS
        .iter()
        .map(|&(file, marks)| (file, marks.iter().map(|&m| m.to_owned()).collect()))
        .collect();
    assert_eq!(found, expected);
}
